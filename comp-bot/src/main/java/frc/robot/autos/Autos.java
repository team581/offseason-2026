package frc.robot.autos;

import com.team581.autos.AutoChooser;
import com.team581.math.MathHelpers;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.profiling.LoopTiming;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.RobotBase;
import frc.robot.config.CompAutoField;
import frc.robot.config.DSOptions;
import frc.robot.robot_manager.RobotManager;
import frc.robot.swerve.Swerve.TrajectoryOwner;
import frc.robot.util.scheduling.SubsystemPriority;
import java.util.LinkedHashSet;
import java.util.Set;

/**
 * Runs the auto picked on the dashboard. While disabled it plans the auto's paths and points the
 * wheels; in autonomous it runs the auto and sends Trailblazer's speeds to swerve.
 */
public class Autos extends StateMachineSubsystem<AutoSelection> {
  private static final String WARMUP_RUNNING_FAULT = "Trailblazer warmup still running";
  private static final String PATH_CALCULATION_RUNNING_FAULT =
      "Trailblazer path calculation still running";

  private static Alliance currentAlliance() {
    return FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
  }

  private static boolean isStationary(ChassisSpeeds speeds) {
    return MathHelpers.getLinearVelocity(speeds) <= 0.10
        && MathUtil.isNear(0, speeds.omegaRadiansPerSecond, Math.toRadians(10.0));
  }

  private final AutoChooser<AutoSelection> autoChooser =
      new AutoChooser<>(AutoSelection.values(), AutoSelection.DO_NOTHING);
  private final RobotManager robot;
  private final Trailblazer trailblazer;

  private TrailblazerAuto<?> auto;
  private AutoSelection autoSelection = AutoSelection.DO_NOTHING;
  private ChassisSpeeds stagedLaunch = new ChassisSpeeds();
  private boolean hasEnabledAuto;
  private boolean wasAutonomousEnabled;

  private String loggedStep = "";
  private boolean loggedNearStart;

  /** One warning per planned path that hits an obstacle, so it gets fixed before a match. */
  private final Set<String> clipFaults = new LinkedHashSet<>();

  public Autos(RobotManager robot, Trailblazer trailblazer) {
    super(SubsystemPriority.AUTOS, AutoSelection.DO_NOTHING);
    this.robot = robot;
    this.trailblazer = trailblazer;
    auto = AutoSelection.DO_NOTHING.create(robot, trailblazer);
    trailblazer.warmUp(CompAutoField.RIGHT_TRENCH_START);
    DogLog.log("Autos/SelectedAutoName", autoSelection.toString());
    DogLog.log("Autos/Step", "IDLE");
    DogLog.log("Autos/AtExpectedStartPose", false);
    DogLog.log("Trailblazer3/AutoEnableObserved", false);
    DogLog.log("Trailblazer3/StagedLaunchFieldSpeeds", stagedLaunch);
    DogLog.log("Trailblazer3/WaitingForPath", "");
    DogLog.log("Trailblazer3/PathPreparationFailure", "");
  }

  /** Sends Trailblazer's command to swerve, or a straight bump crossing while on the bump. */
  private void followPath(boolean firstTick) {
    var pose = robot.localization.getPose();
    var measuredSpeeds = robot.swerve.getFieldRelativeSpeeds();
    long followerStart = LoopTiming.start();
    var result = trailblazer.update(pose, measuredSpeeds, robot.swerve.getModuleAnglesRadians());
    LoopTiming.end("Scheduler/Autos/FollowerUpdate", followerStart);

    var crossing = robot.localization.imu.bumpCrossingTracker.getState();
    boolean crossingBump = auto.canDrive() && AutoActions.hasBumpCrossingOverride(result, crossing);
    var command =
        crossingBump
            ? AutoActions.bumpCrossingCommand(result, crossing, auto.alliance)
            : result.commandedFieldSpeeds();
    if (firstTick || crossingBump) {
      // Sent directly (not ramped) so the first command doesn't ramp up from rest.
      robot.swerve.setDirectTrajectoryCommand(
          command, crossingBump ? TrajectoryOwner.BUMP : TrajectoryOwner.FIRST_ENABLED);
    } else {
      robot.swerve.setTrajectoryCommand(command, result.velocityStep());
    }
    trailblazer.log(command, measuredSpeeds);
  }

  private void logStep(String step) {
    if (!step.equals(loggedStep)) {
      DogLog.log("Autos/Step", step);
      loggedStep = step;
    }
  }

  private void prepareWhileOutOfAuto(AutoSelection selection) {
    boolean leftAuto = wasAutonomousEnabled;
    if (leftAuto) {
      select(AutoSelection.DO_NOTHING);
      wasAutonomousEnabled = false;
      DogLog.log("Trailblazer3/AutoEnableObserved", false);
    }
    if (autoSelection != selection || auto.alliance != currentAlliance()) {
      select(selection);
    }

    var pose = robot.localization.getPose();
    boolean disabled = DriverStation.isDisabled();
    boolean autonomous = DriverStation.isAutonomous();
    if (disabled
        && !hasEnabledAuto
        && DSOptions.RESET_POSE_FOR_AUTO.getAsBoolean()
        && (RobotBase.isSimulation() || autonomous || DriverStation.isFMSAttached())) {
      pose = auto.startPose();
      robot.localization.resetPose(pose);
    }

    boolean stageLaunch =
        disabled && autonomous && isStationary(robot.swerve.getFieldRelativeSpeeds());
    if (disabled) {
      auto.prepareWhileDisabled(pose, autonomous, stageLaunch);
    }
    // Enabled teleop leaves swerve to teleop features like auto align.
    if (disabled || leftAuto) {
      setStagedLaunch(stageLaunch ? auto.stagedLaunch(pose) : new ChassisSpeeds());
    }
    logStep("IDLE");
    boolean nearStart = auto.isNearStartPose(pose);
    if (nearStart != loggedNearStart) {
      DogLog.log("Autos/AtExpectedStartPose", nearStart);
      loggedNearStart = nearStart;
    }
  }

  private void select(AutoSelection selection) {
    trailblazer.stop();
    auto.forgetPlans();
    auto = selection.create(robot, trailblazer);
    autoSelection = selection;
    DogLog.log("Autos/SelectedAutoName", selection.toString());
  }

  /** Points the wheels for the first command while disabled; zero lets swerve go idle. */
  private void setStagedLaunch(ChassisSpeeds launch) {
    if (launch.vxMetersPerSecond == 0
        && launch.vyMetersPerSecond == 0
        && launch.omegaRadiansPerSecond == 0) {
      robot.swerve.clearTrajectoryCommand();
    } else {
      robot.swerve.setDirectTrajectoryCommand(launch, TrajectoryOwner.STAGED);
    }
    if (!launch.equals(stagedLaunch)) {
      DogLog.log("Trailblazer3/StagedLaunchFieldSpeeds", launch);
      stagedLaunch = launch;
    }
  }

  private void updateFaults() {
    if (trailblazer.isWarmingUp()) {
      DogLog.logFault(WARMUP_RUNNING_FAULT, AlertType.kWarning);
    } else {
      DogLog.clearFault(WARMUP_RUNNING_FAULT);
    }
    if (auto.isPlanning()) {
      DogLog.logFault(PATH_CALCULATION_RUNNING_FAULT, AlertType.kWarning);
    } else {
      DogLog.clearFault(PATH_CALCULATION_RUNNING_FAULT);
    }
    // While a path is being replanned it has no clips yet; keep the last ones so the faults
    // don't blink off and back on
    if (auto.isPlanning()) {
      return;
    }
    var current = new LinkedHashSet<String>();
    for (var clip : auto.clips()) {
      current.add(clip.faultMessage());
    }
    for (var stale : clipFaults) {
      if (!current.contains(stale)) {
        DogLog.clearFault(stale);
      }
    }
    for (var fault : current) {
      DogLog.logFault(fault, AlertType.kWarning);
    }
    clipFaults.clear();
    clipFaults.addAll(current);
  }

  @Override
  protected AutoSelection getNextState(AutoSelection currentState) {
    return DriverStation.isEnabled() ? currentState : autoChooser.getSelectedAuto();
  }

  @Override
  protected void whileInState(AutoSelection selection) {
    if (!DriverStation.isAutonomousEnabled()) {
      prepareWhileOutOfAuto(selection);
      trailblazer.logPlannedPath();
      updateFaults();
      return;
    }

    boolean firstTick = !wasAutonomousEnabled;
    if (firstTick) {
      if (autoSelection != selection || auto.alliance != currentAlliance()) {
        select(selection);
      }
      if (!auto.hasPlannedAhead()
          && !hasEnabledAuto
          && DSOptions.RESET_POSE_FOR_AUTO.getAsBoolean()
          && RobotBase.isSimulation()) {
        robot.localization.resetPose(auto.startPose());
      }
      DogLog.log("Trailblazer3/AutoEnableObserved", true);
      robot.localization.consumePoseReset();
      wasAutonomousEnabled = true;
      loggedStep = "";
    }
    hasEnabledAuto = true;

    long stateMachineStart = LoopTiming.start();
    auto.periodic();
    LoopTiming.end("Scheduler/Autos/StateMachine", stateMachineStart);
    updateFaults();
    logStep(auto.getState().name());
    followPath(firstTick);
  }
}
