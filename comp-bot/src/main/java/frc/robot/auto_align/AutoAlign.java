package frc.robot.auto_align;

import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.robot_manager.RobotManager;
import frc.robot.robot_manager.RobotState;
import frc.robot.util.scheduling.SubsystemPriority;
import java.util.function.BooleanSupplier;
import org.jspecify.annotations.Nullable;

/**
 * Hold-to-align: on press, picks the closest {@link AutoAlignTarget} and runs its routine, the way
 * {@code Autos} runs the selected auto. Its state follows the routine's.
 */
public final class AutoAlign extends StateMachineSubsystem<AutoAlignState> {
  private final RobotManager robot;
  private final Trailblazer trailblazer;
  private final BooleanSupplier alignRequested;
  private final BooleanSupplier mechanismReady;

  private boolean requested;
  private Pose2d pose = Pose2d.kZero;
  private AutoAlignTarget target = AutoAlignTarget.HUB_FRONT;
  private @Nullable WaitingAlign routine;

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

  @Override
  protected void afterTransition(AutoAlignState newState) {
    switch (newState) {
      case IDLE -> {
        if (routine != null) {
          routine.cancel();
          routine = null;
        } else {
          trailblazer.stop();
        }
        robot.swerve.clearTrajectoryCommand();
      }
      case PLANNING -> {
        if (routine == null) {
          var alliance = FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
          target = AutoAlignTarget.closest(pose, alliance);
          routine = target.create(robot, trailblazer, mechanismReady);
        }
      }
      default -> {}
    }
    DogLog.log("AutoAlign/Target", newState == AutoAlignState.IDLE ? "NONE" : target.name());
  }

  @Override
  protected void collectInputs() {
    requested = alignRequested.getAsBoolean();
    pose = robot.localization.getPose();
  }

  @Override
  protected AutoAlignState getNextState(AutoAlignState currentState) {
    if (!requested) {
      return AutoAlignState.IDLE;
    }
    return currentState == AutoAlignState.IDLE ? AutoAlignState.PLANNING : currentState;
  }

  @Override
  protected void whileInState(AutoAlignState state) {
    var current = routine;
    if (state == AutoAlignState.IDLE || current == null) {
      return;
    }
    current.periodic();
    setStateFromRequest(current.getState());
    var measuredSpeeds = robot.swerve.getFieldRelativeSpeeds();
    var result =
        trailblazer.update(
            robot.localization.getPose(), measuredSpeeds, robot.swerve.trajectoryHeadingOverride());
    robot.swerve.setTrajectoryCommand(result.commandedFieldSpeeds(), result.velocityStep());
    trailblazer.log(result.commandedFieldSpeeds(), measuredSpeeds);
  }
}
