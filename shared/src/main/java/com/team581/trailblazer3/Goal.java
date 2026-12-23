package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.field.FieldGeometry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import org.jspecify.annotations.Nullable;

/**
 * One point of a segment, made by the segment builder.
 *
 * @param pose where the point is, and which way to face there if {@code heading} is set
 * @param passType whether the robot drives through, stops, or ends the segment moving
 * @param withinMeters how far from a through point the robot may round the corner
 * @param passSpeed speed limit at the point, in m/s
 * @param maxOverrunMeters how far past a moving finish the robot may coast
 * @param finishTolerance when a stop counts as reached
 * @param marker event recorded when the robot passes the point
 * @param heading how to turn to the pose's heading, or null when the point has none and the robot
 *     keeps turning toward the next heading; a stop always has one
 */
public record Goal(
    Pose2d pose,
    PassType passType,
    double withinMeters,
    double passSpeed,
    double maxOverrunMeters,
    FinishTolerance finishTolerance,
    @Nullable Enum<?> marker,
    @Nullable HeadingPlan heading) {
  public enum PassType {
    STOP,
    THROUGH,
    FINISH_THROUGH
  }

  /** When a stop counts as reached: position, heading, speed, turn rate, and settle time (SI). */
  public record FinishTolerance(
      double positionMeters,
      double headingRadians,
      double linearSpeed,
      double angularSpeed,
      double dwellSeconds) {
    public static final FinishTolerance DEFAULT =
        new FinishTolerance(0.03, Math.toRadians(2), 0.10, 0.10, 0.10);

    public FinishTolerance {
      nonnegative(positionMeters);
      nonnegative(headingRadians);
      nonnegative(linearSpeed);
      nonnegative(angularSpeed);
      nonnegative(dwellSeconds);
    }
  }

  static final double DEFAULT_WITHIN_METERS = 0.25;

  public Goal {
    checkArgument(
        Double.isFinite(pose.getX())
            && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getRotation().getRadians()),
        "Nonfinite goal pose");
    requireNonNull(passType);
    requireNonNull(finishTolerance);
    checkArgument(passType != PassType.STOP || heading != null, "A stop needs a heading");
    nonnegative(withinMeters);
    checkArgument(
        !Double.isNaN(maxOverrunMeters) && maxOverrunMeters >= 0, "Expected a nonnegative overrun");
    checkArgument(
        passType == PassType.FINISH_THROUGH || Double.isFinite(maxOverrunMeters),
        "Expected a finite overrun");
    checkArgument(
        !Double.isNaN(passSpeed)
            && passSpeed >= 0
            && !(passType == PassType.FINISH_THROUGH
                && (!Double.isFinite(passSpeed) || passSpeed == 0 || maxOverrunMeters == 0)),
        "Invalid goal speed or overrun");
  }

  private static void nonnegative(double value) {
    checkArgument(Double.isFinite(value) && value >= 0, "Expected a finite nonnegative value");
  }

  /** A stop that settles at {@code pose}, facing its heading. */
  public static Goal stop(Pose2d pose) {
    return new Goal(
        pose,
        PassType.STOP,
        DEFAULT_WITHIN_METERS,
        0,
        0,
        FinishTolerance.DEFAULT,
        null,
        HeadingPlan.AT_POINT);
  }

  /** A point to drive past, without a heading. */
  static Goal through(Translation2d point) {
    return new Goal(
        new Pose2d(point, Rotation2d.kZero),
        PassType.THROUGH,
        DEFAULT_WITHIN_METERS,
        Double.POSITIVE_INFINITY,
        0,
        FinishTolerance.DEFAULT,
        null,
        null);
  }

  /** The same point on the Red side. */
  Goal flip(FieldGeometry field) {
    return new Goal(
        field.flipPose(pose),
        passType,
        withinMeters,
        passSpeed,
        maxOverrunMeters,
        finishTolerance,
        marker,
        heading == null ? null : heading.flip(field));
  }
}
