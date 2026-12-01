package frc.robot.auto_align;

import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.model.AutoSegment;
import com.team581.trailblazer3.runtime.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.autos.SegmentPreparer;
import frc.robot.autos.TrailblazerDriver;
import frc.robot.robot_manager.RobotState;
import frc.robot.util.scheduling.SubsystemPriority;
import java.util.Optional;
import java.util.function.BooleanSupplier;

/**
 * Hold-to-align: picks the closest {@link AutoAlignTarget} on press and drives its points. If the
 * mechanism is not ready yet, the robot stops at the target's wait point until it is.
 */
public final class AutoAlign extends StateMachineSubsystem<AutoAlignState> {
  private final TrailblazerDriver driver;
  private final Trailblazer trailblazer;
  private final BooleanSupplier alignRequested;
  private final BooleanSupplier mechanismReady;

  private boolean requested;
  private boolean ready;
  private Pose2d pose = Pose2d.kZero;
  private AutoAlignTarget target = AutoAlignTarget.HUB_FRONT;
  private Alliance alliance = Alliance.Blue;
  private SegmentPreparer preparer;
  private Optional<AutoSegment> active = Optional.empty();

  public AutoAlign(TrailblazerDriver driver) {
    this(
        driver,
        () -> driver.robot().getState() == RobotState.AUTO_ALIGN && DriverStation.isTeleopEnabled(),
        () -> driver.robot().isAutoAlignMechanismReady());
  }

  AutoAlign(
      TrailblazerDriver driver, BooleanSupplier alignRequested, BooleanSupplier mechanismReady) {
    super(SubsystemPriority.AUTO_ALIGN, AutoAlignState.IDLE);
    this.driver = requireNonNull(driver);
    this.trailblazer = driver.trailblazer();
    this.alignRequested = requireNonNull(alignRequested);
    this.mechanismReady = requireNonNull(mechanismReady);
    this.preparer = new SegmentPreparer(trailblazer, alliance, driver.pathExecutor());
    DogLog.log("AutoAlign/Target", "NONE");
  }

  public AutoAlignTarget getTarget() {
    return target;
  }

  /** Prepares {@code segment} from the current pose and starts it once its path is ready. */
  private void drive(AutoSegment segment) {
    if (isActive(segment)) {
      return;
    }
    preparer.request(segment, pose);
    preparer
        .readyFrom(segment, pose)
        .ifPresent(plan -> {
          trailblazer.activateFromMeasured(plan.segment());
          active = Optional.of(segment);
        });
  }

  private boolean isActive(AutoSegment segment) {
    return active.filter(segment::equals).isPresent();
  }

  @Override
  protected void afterTransition(AutoAlignState newState) {
    if (newState == AutoAlignState.IDLE) {
      preparer.discard();
      trailblazer.cancel();
      driver.robot().swerve.clearTrajectoryCommand();
      active = Optional.empty();
    } else if (newState == AutoAlignState.PLANNING) {
      alliance = FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
      target = AutoAlignTarget.closest(pose, alliance);
      preparer = new SegmentPreparer(trailblazer, alliance, driver.pathExecutor());
      active = Optional.empty();
      // Hold position while planning: with no segment the follower commands zero.
      trailblazer.cancel();
      driver.startRun();
    }
    DogLog.log("AutoAlign/Target", newState == AutoAlignState.IDLE ? "NONE" : target.name());
  }

  @Override
  protected void collectInputs() {
    requested = alignRequested.getAsBoolean();
    ready = mechanismReady.getAsBoolean();
    pose = driver.robot().localization.getPose();
  }

  @Override
  protected AutoAlignState getNextState(AutoAlignState currentState) {
    if (!requested) {
      return AutoAlignState.IDLE;
    }
    return switch (currentState) {
      case IDLE -> AutoAlignState.PLANNING;
      case PLANNING -> {
        if (isActive(target.path.direct())) {
          yield AutoAlignState.ALIGNING;
        }
        yield isActive(target.path.toWait()) ? AutoAlignState.WAITING : currentState;
      }
      case WAITING -> isActive(target.path.fromWait()) ? AutoAlignState.ALIGNING : currentState;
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
    driver.drive(TrailblazerDriver.AUTO_ALIGN, false, true, alliance);
  }
}
