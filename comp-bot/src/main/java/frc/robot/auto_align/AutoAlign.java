package frc.robot.auto_align;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.robot_manager.RobotManager;
import frc.robot.robot_manager.RobotState;
import frc.robot.util.scheduling.SubsystemPriority;
import java.util.function.BooleanSupplier;
import org.jspecify.annotations.Nullable;

/**
 * Hold-to-align: on press, picks the closest {@link AutoAlignTarget} and drives its path. If the
 * mechanism isn't ready yet, the robot waits at the target's wait point until it is.
 */
public final class AutoAlign extends StateMachineSubsystem<AutoAlignState> {
  private final RobotManager robot;
  private final Trailblazer trailblazer;
  private final BooleanSupplier alignRequested;
  private final BooleanSupplier mechanismReady;

  private boolean requested;
  private boolean ready;
  private Pose2d pose = Pose2d.kZero;
  private ChassisSpeeds speeds = new ChassisSpeeds();
  private AutoAlignTarget target = AutoAlignTarget.HUB_FRONT;
  private Alliance alliance = Alliance.Blue;
  private @Nullable AutoSegment driving;

  public AutoAlign(RobotManager robot, Trailblazer trailblazer) {
    this(
        robot,
        trailblazer,
        () -> robot.getState() == RobotState.AUTO_ALIGN && DriverStation.isTeleopEnabled(),
        robot::isAutoAlignMechanismReady);
  }

  AutoAlign(
      RobotManager robot,
      Trailblazer trailblazer,
      BooleanSupplier alignRequested,
      BooleanSupplier mechanismReady) {
    super(SubsystemPriority.AUTO_ALIGN, AutoAlignState.IDLE);
    this.robot = robot;
    this.trailblazer = trailblazer;
    this.alignRequested = alignRequested;
    this.mechanismReady = mechanismReady;
    DogLog.log("AutoAlign/Target", "NONE");
  }

  public AutoAlignTarget getTarget() {
    return target;
  }

  /**
   * Plans {@code segment} from where the robot will be when the plan is ready, and starts it once
   * it is. The robot may still be moving when align is pressed.
   */
  private void drive(AutoSegment segment) {
    if (isDriving(segment)) {
      return;
    }
    trailblazer.plan(segment, alliance, pose, speeds);
    if (trailblazer.isReady(segment, alliance, pose)) {
      // Start from the robot's measured speed, not the last command.
      trailblazer.stop();
      trailblazer.drive(segment, alliance);
      driving = segment;
    }
  }

  private void forgetPlans() {
    var path = target.path;
    trailblazer.forget(ImmutableList.of(path.direct(), path.toWait(), path.fromWait()));
  }

  private boolean isDriving(AutoSegment segment) {
    return segment.equals(driving);
  }

  @Override
  protected void afterTransition(AutoAlignState newState) {
    switch (newState) {
      case IDLE -> {
        forgetPlans();
        trailblazer.stop();
        robot.swerve.clearTrajectoryCommand();
        driving = null;
      }
      case PLANNING -> {
        alliance = FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
        target = AutoAlignTarget.closest(pose, alliance);
        driving = null;
        // Hold still while planning: with no path, Trailblazer commands zero.
        trailblazer.stop();
      }
      default -> {}
    }
    DogLog.log("AutoAlign/Target", newState == AutoAlignState.IDLE ? "NONE" : target.name());
  }

  @Override
  protected void collectInputs() {
    requested = alignRequested.getAsBoolean();
    ready = mechanismReady.getAsBoolean();
    pose = robot.localization.getPose();
    speeds = robot.swerve.getFieldRelativeSpeeds();
  }

  @Override
  protected AutoAlignState getNextState(AutoAlignState currentState) {
    if (!requested) {
      return AutoAlignState.IDLE;
    }
    var path = target.path;
    return switch (currentState) {
      case IDLE -> AutoAlignState.PLANNING;
      case PLANNING -> {
        if (isDriving(path.direct())) {
          yield AutoAlignState.ALIGNING;
        }
        yield isDriving(path.toWait()) ? AutoAlignState.WAITING : currentState;
      }
      case WAITING -> isDriving(path.fromWait()) ? AutoAlignState.ALIGNING : currentState;
      case ALIGNING -> trailblazer.atGoal() ? AutoAlignState.ALIGNED : currentState;
      case ALIGNED -> currentState;
    };
  }

  @Override
  protected void whileInState(AutoAlignState state) {
    switch (state) {
      case IDLE -> {
        return;
      }
      case PLANNING -> drive(ready ? target.path.direct() : target.path.toWait());
      case WAITING -> {
        if (ready && trailblazer.atGoal()) {
          drive(target.path.fromWait());
        }
      }
      default -> {}
    }
    var measuredSpeeds = robot.swerve.getFieldRelativeSpeeds();
    var result =
        trailblazer.update(
            robot.localization.getPose(), measuredSpeeds, robot.swerve.getModuleAnglesRadians());
    robot.swerve.setTrajectoryCommand(result.commandedFieldSpeeds(), result.velocityStep());
    trailblazer.log(result.commandedFieldSpeeds(), measuredSpeeds);
  }
}
