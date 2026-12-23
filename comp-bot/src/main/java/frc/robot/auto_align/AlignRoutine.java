package frc.robot.auto_align;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.autos.TrailblazerRoutine;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import org.jspecify.annotations.Nullable;

/**
 * A teleop auto align: written like an auto, but each segment is planned from wherever the robot is
 * when it starts, however it is moving.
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
   * Drives {@code blueSegment} from however the robot is moving. It starts right away, before the
   * path is planned.
   */
  @Override
  protected final void drive(AutoSegment blueSegment) {
    if (isDriving(blueSegment) || failure != null) {
      return;
    }
    trailblazer.driveFrom(
        blueSegment, alliance, robot.localization.getPose(), robot.swerve.getFieldRelativeSpeeds());
    driving = blueSegment;
  }

  /** Whether {@code blueSegment} is the segment being driven. */
  protected final boolean isDriving(AutoSegment blueSegment) {
    return blueSegment.equals(driving);
  }

  /** Stops driving. With no segment, Trailblazer commands zero. */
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
    if (failure == null && driving != null) {
      failure = trailblazer.planFailure(driving, alliance);
    }
    return failure;
  }

  /** The segment being driven, or empty, for telemetry. */
  final String route() {
    return driving == null ? "" : driving.id();
  }
}
