package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.field.FieldGeometry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import org.jspecify.annotations.Nullable;

/**
 * One point of a segment. Made by the segment builder ({@code through}, {@code stopAt}, {@code
 * finishThrough}).
 *
 * @param pose where the point is (and its heading, if it has one)
 * @param passType whether the robot drives through, stops, or ends the segment moving
 * @param withinMeters how far from a through point the robot may round the corner
 * @param passSpeed speed limit at the point, in m/s
 * @param maxOverrunMeters how far past a moving finish the robot may coast
 * @param finishTolerance when a stop counts as reached
 * @param marker event recorded when the robot passes the point
 * @param heading which way to face, or null to keep turning toward the next heading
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
    public FinishTolerance {
      nonnegative(positionMeters);
      nonnegative(headingRadians);
      nonnegative(linearSpeed);
      nonnegative(angularSpeed);
      nonnegative(dwellSeconds);
    }
  }

  public Goal {
    checkArgument(
        Double.isFinite(pose.getX())
            && Double.isFinite(pose.getY())
            && Double.isFinite(pose.getRotation().getRadians()),
        "Nonfinite goal pose");
    requireNonNull(passType);
    requireNonNull(finishTolerance);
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
    return create(pose, PassType.STOP, 0, 0);
  }

  static Goal through(Translation2d point) {
    return create(
        new Pose2d(point, Rotation2d.kZero), PassType.THROUGH, Double.POSITIVE_INFINITY, 0);
  }

  static Goal through(Pose2d pose) {
    return through(pose.getTranslation())
        .withPose(pose)
        .withHeading(HeadingPlan.to(pose.getRotation()));
  }

  static Goal finishThrough(Translation2d point, double speed) {
    return create(
        new Pose2d(point, Rotation2d.kZero),
        PassType.FINISH_THROUGH,
        speed,
        Double.POSITIVE_INFINITY);
  }

  static Goal finishThrough(Pose2d pose, double speed) {
    return create(pose, PassType.FINISH_THROUGH, speed, Double.POSITIVE_INFINITY)
        .withHeading(HeadingPlan.to(pose.getRotation()));
  }

  private static Goal create(Pose2d pose, PassType type, double speed, double overrun) {
    return new Goal(
        pose,
        type,
        0.25,
        speed,
        overrun,
        new FinishTolerance(0.03, Math.toRadians(2), 0.10, 0.10, 0.10),
        null,
        null);
  }

  /** The heading plan to change: the one set on this point, or a stop's own heading. */
  HeadingPlan headingToChange() {
    if (heading != null) {
      return heading;
    }
    if (passType == PassType.STOP) {
      return HeadingPlan.to(pose.getRotation());
    }
    throw new IllegalStateException("Give this point a heading before changing how it turns");
  }

  Goal withHeading(HeadingPlan plan) {
    return new Goal(
        pose, passType, withinMeters, passSpeed, maxOverrunMeters, finishTolerance, marker, plan);
  }

  Goal withPassSpeed(double metersPerSecond) {
    return new Goal(
        pose,
        passType,
        withinMeters,
        metersPerSecond,
        maxOverrunMeters,
        finishTolerance,
        marker,
        heading);
  }

  Goal withPose(Pose2d target) {
    return new Goal(
        target,
        passType,
        withinMeters,
        passSpeed,
        maxOverrunMeters,
        finishTolerance,
        marker,
        heading);
  }

  Goal withWithin(double meters) {
    return new Goal(
        pose, passType, meters, passSpeed, maxOverrunMeters, finishTolerance, marker, heading);
  }

  Goal withMarker(Enum<?> event) {
    return new Goal(
        pose, passType, withinMeters, passSpeed, maxOverrunMeters, finishTolerance, event, heading);
  }

  Goal withFinishTolerance(FinishTolerance tolerance) {
    return new Goal(
        pose, passType, withinMeters, passSpeed, maxOverrunMeters, tolerance, marker, heading);
  }

  /**
   * Moves a point written in a target's own frame (+x toward the target) onto {@code placement}.
   */
  Goal placedAt(Pose2d placement) {
    var placed =
        withPose(
            new Pose2d(
                pose.getTranslation()
                    .rotateBy(placement.getRotation())
                    .plus(placement.getTranslation()),
                pose.getRotation().plus(placement.getRotation())));
    return heading == null ? placed : placed.withHeading(heading.placedAt(placement));
  }

  /** The same point on the Red side. */
  Goal flip(FieldGeometry field) {
    var transformed = withPose(field.flipPose(pose));
    return heading == null ? transformed : transformed.withHeading(heading.flip(field));
  }
}
