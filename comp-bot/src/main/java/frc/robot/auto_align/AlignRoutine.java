package frc.robot.auto_align;

import com.google.common.collect.ImmutableList;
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

  protected AlignRoutine(
      S initialState, RobotManager robot, Trailblazer trailblazer, List<AutoSegment> blueSegments) {
    super(initialState, robot, trailblazer);
    segments = ImmutableList.copyOf(blueSegments);
  }

  /** Stops driving and throws away this routine's plans. */
  public final void cancel() {
    trailblazer.forget(segments);
    stopDriving();
  }

  /**
   * Plans {@code blueSegment} from where the robot will be when the plan is ready, and starts it
   * once it is.
   */
  @Override
  protected final void drive(AutoSegment blueSegment) {
    if (isDriving(blueSegment)) {
      return;
    }
    var pose = robot.localization.getPose();
    trailblazer.plan(blueSegment, alliance, pose, robot.swerve.getFieldRelativeSpeeds());
    if (trailblazer.isReady(blueSegment, alliance, pose)) {
      // Start from the robot's measured speed, not the last command.
      trailblazer.stop();
      trailblazer.drive(blueSegment, alliance);
      driving = blueSegment;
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
}
