package frc.robot.auto_align;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.autos.TrailblazerRoutine;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import org.jspecify.annotations.Nullable;

/**
 * A teleop auto align: written like an auto, but each segment is planned from wherever the robot is
 * when it starts, moving or not, and starts from the robot's measured speed.
 *
 * <p>Call {@link #drive} every loop until {@link #isDriving} says the segment started.
 */
public abstract class AlignRoutine<S extends Enum<S>> extends TrailblazerRoutine<S> {
  private final List<AutoSegment> segments;
  private @Nullable AutoSegment driving;
  private @Nullable String failure;

  protected AlignRoutine(
      S initialState, RobotManager robot, Trailblazer trailblazer, List<AutoSegment> blueSegments) {
    super(initialState, robot, trailblazer);
    segments = List.copyOf(blueSegments);
  }

  /** Stops driving and throws away this routine's plans. */
  public final void cancel() {
    trailblazer.forget(segments);
    failure = null;
    stopDriving();
  }

  /**
   * Plans {@code blueSegment} from where the robot will be when the plan is ready, and starts it
   * once it is.
   */
  @Override
  protected final void drive(AutoSegment blueSegment) {
    if (isDriving(blueSegment) || failure != null) {
      return;
    }
    switch (trailblazer.prepare(
        blueSegment,
        alliance,
        robot.localization.getPose(),
        robot.swerve.getFieldRelativeSpeeds())) {
      case READY -> {
        // Start from the robot's measured speed, not the last command.
        trailblazer.stop();
        trailblazer.drive(blueSegment, alliance);
        driving = blueSegment;
      }
      case PLANNING -> {}
      case FAILED -> failure = trailblazer.planFailure(blueSegment, alliance);
    }
  }

  /** Whether {@code blueSegment} is the segment being driven. */
  protected final boolean isDriving(AutoSegment blueSegment) {
    return blueSegment.equals(driving);
  }

  /** Stops driving. With no path, Trailblazer commands zero. */
  @Override
  protected final void stopDriving() {
    driving = null;
    trailblazer.stop();
  }

  /** What has to happen before the robot moves on, or empty when nothing does. */
  protected String waitingFor() {
    return "";
  }

  /** Why this routine can't go on, or null. It stays failed until align is pressed again. */
  final @Nullable String failure() {
    return failure;
  }

  /** The segment being driven, or empty, for telemetry. */
  final String route() {
    return driving == null ? "" : driving.id();
  }
}
