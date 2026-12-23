package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static com.google.common.base.Preconditions.checkState;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.Goal.FinishTolerance;
import com.team581.trailblazer3.Goal.PassType;
import com.team581.trailblazer3.HeadingPlan.GatePolicy;
import com.team581.trailblazer3.HeadingPlan.TurnDirection;
import com.team581.trailblazer3.field.FieldGeometry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.function.BiConsumer;
import java.util.function.Supplier;
import org.jspecify.annotations.Nullable;

/**
 * A path for the robot to drive: points in order, ending in a stop or a moving finish. Write one
 * with {@link Trailblazer#segment}, on the Blue side; Trailblazer mirrors it for Red.
 */
public record AutoSegment(String id, Limits limits, List<Goal> goals) {
  /**
   * Speed limits for one segment, in SI units. Infinity means "as fast as the robot can", which is
   * the default.
   */
  public record Limits(
      double maxSpeed,
      double maxAcceleration,
      double maxBraking,
      double maxAngularSpeed,
      double maxAngularAcceleration) {
    public static final Limits ROBOT_MAXIMUM =
        new Limits(
            Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY,
            Double.POSITIVE_INFINITY);

    public Limits {
      for (double cap :
          new double[] {
            maxSpeed, maxAcceleration, maxBraking, maxAngularSpeed, maxAngularAcceleration
          }) {
        checkArgument(cap > 0, "Speed limits must be positive");
      }
    }

    /** "robot maximum", or the limits this segment sets, like "max speed 3.0 m/s". */
    public String describe() {
      var parts = new ArrayList<String>();
      if (Double.isFinite(maxSpeed)) {
        parts.add(String.format(Locale.ROOT, "max speed %.2f m/s", maxSpeed));
      }
      if (Double.isFinite(maxAcceleration)) {
        parts.add(String.format(Locale.ROOT, "max acceleration %.2f m/s²", maxAcceleration));
      }
      if (Double.isFinite(maxBraking)) {
        parts.add(String.format(Locale.ROOT, "max braking %.2f m/s²", maxBraking));
      }
      if (Double.isFinite(maxAngularSpeed)) {
        parts.add(String.format(Locale.ROOT, "max turn %.0f°/s", Math.toDegrees(maxAngularSpeed)));
      }
      if (Double.isFinite(maxAngularAcceleration)) {
        parts.add(
            String.format(
                Locale.ROOT, "max turn accel %.0f°/s²", Math.toDegrees(maxAngularAcceleration)));
      }
      return parts.isEmpty() ? "robot maximum" : String.join(", ", parts);
    }
  }

  public AutoSegment {
    requireNonNull(limits);
    checkArgument(
        id != null && !id.isBlank() && !goals.isEmpty() && goals.size() <= 128,
        "A segment needs an id and 1 to 128 points");
    var markers = new HashSet<Enum<?>>();
    for (int i = 0; i < goals.size(); i++) {
      var goal = goals.get(i);
      checkArgument(
          goal.marker() == null || markers.add(goal.marker()),
          "%s: marker %s is used twice",
          id,
          goal.marker());
      checkArgument(
          i >= goals.size() - 1 || goal.passType() == PassType.THROUGH,
          "%s: only the last point can stop or end the segment",
          id);
      checkArgument(
          i != goals.size() - 1 || goal.passType() != PassType.THROUGH,
          "%s: the last point must stop or end the segment",
          id);
    }
    goals = List.copyOf(goals);
  }

  /** This segment on {@code alliance}'s side of {@code field}. */
  public AutoSegment forAlliance(Alliance alliance, FieldGeometry field) {
    return alliance == Alliance.Blue
        ? this
        : new AutoSegment(id, limits, goals.stream().map(goal -> goal.flip(field)).toList());
  }

  /** Where the segment ends, as authored. */
  public Pose2d endPose() {
    return goals.get(goals.size() - 1).pose();
  }

  /**
   * Builds a segment one point at a time. The robot drives through every point but the last, where
   * it stops, or keeps moving with {@code endSpeed}. Calls like {@code within}, {@code
   * counterClockwise}, and {@code mark} change the point added just before them, in any order.
   */
  public static final class Builder {
    /** A point as written. {@link #resolve} turns it into a {@link Goal} once, in {@code build}. */
    private static final class Draft {
      private final Translation2d position;
      private final @Nullable Rotation2d heading;

      private double withinMeters = Double.NaN;
      private double endSpeed = Double.NaN;
      private double headingOffsetMeters;
      private double headingTolerance = Double.NaN;
      private TurnDirection direction = TurnDirection.SHORTEST;
      private GatePolicy gate = GatePolicy.SOFT;
      private @Nullable Enum<?> marker;

      private Draft(Translation2d position, @Nullable Rotation2d heading) {
        this.position = requireNonNull(position);
        this.heading = heading;
      }

      private Goal resolve(String id, @Nullable Pose2d frame, boolean last) {
        boolean moving = Double.isFinite(endSpeed);
        checkState(last || !moving, "%s: endSpeed only works on the last point", id);
        checkState(
            !last || Double.isNaN(withinMeters),
            "%s: within only works on a point the robot drives through",
            id);
        checkState(
            !last || moving || heading != null,
            "%s: the last point needs a heading, like .point(x, y, degrees)",
            id);
        checkState(
            !last || moving || Double.isNaN(headingTolerance),
            "%s: headingTolerance only works on a point the robot passes",
            id);
        checkState(
            !moving || gate == GatePolicy.SOFT,
            "%s: a moving finish can't wait for its heading",
            id);
        checkState(
            heading != null
                || (Double.isNaN(headingTolerance)
                    && headingOffsetMeters == 0
                    && direction == TurnDirection.SHORTEST
                    && gate == GatePolicy.SOFT),
            "%s: give this point a heading before changing how it turns",
            id);
        var authored = new Pose2d(position, heading == null ? Rotation2d.kZero : heading);
        var pose = frame == null ? authored : place(authored, frame);
        var turn = HeadingPlan.AT_POINT;
        return new Goal(
            pose,
            !last ? PassType.THROUGH : moving ? PassType.FINISH_THROUGH : PassType.STOP,
            Double.isNaN(withinMeters) ? Goal.DEFAULT_WITHIN_METERS : withinMeters,
            !last ? Double.POSITIVE_INFINITY : moving ? endSpeed : 0,
            moving ? Double.POSITIVE_INFINITY : 0,
            FinishTolerance.DEFAULT,
            marker,
            heading == null
                ? null
                : new HeadingPlan(
                    headingOffsetMeters,
                    direction,
                    gate,
                    Double.isNaN(headingTolerance) ? turn.toleranceRadians() : headingTolerance,
                    turn.angularSpeedTolerance(),
                    turn.dwellSeconds(),
                    !Double.isNaN(headingTolerance)));
      }
    }

    private record SourceCapture(
        String className, BiConsumer<AutoSegment, List<Integer>> consumer) {}

    private static final ThreadLocal<SourceCapture> SOURCE_CAPTURE = new ThreadLocal<>();

    /** Lets the preview app see which source line wrote each point. */
    public static <T> T captureGoalSources(
        String className, BiConsumer<AutoSegment, List<Integer>> consumer, Supplier<T> build) {
      SourceCapture previous = SOURCE_CAPTURE.get();
      SOURCE_CAPTURE.set(new SourceCapture(className, consumer));
      try {
        return build.get();
      } finally {
        if (previous == null) {
          SOURCE_CAPTURE.remove();
        } else {
          SOURCE_CAPTURE.set(previous);
        }
      }
    }

    /** Moves a pose written in a target's own frame (+x along its heading) onto the target. */
    private static Pose2d place(Pose2d local, Pose2d target) {
      return new Pose2d(
          local.getTranslation().rotateBy(target.getRotation()).plus(target.getTranslation()),
          local.getRotation().plus(target.getRotation()));
    }

    private final String id;
    private Limits limits = Limits.ROBOT_MAXIMUM;
    private final List<Draft> points = new ArrayList<>();
    private @Nullable Pose2d frame;
    private final @Nullable List<Integer> pointLines =
        SOURCE_CAPTURE.get() == null ? null : new ArrayList<>();

    Builder(String id) {
      this.id = id;
    }

    // ----- Points -----

    /** Resolves every point, on the field and with its heading, and makes the segment. */
    public AutoSegment build() {
      checkState(!points.isEmpty(), "%s: add a point", id);
      var goals = new ArrayList<Goal>();
      for (int i = 0; i < points.size(); i++) {
        goals.add(points.get(i).resolve(id, frame, i == points.size() - 1));
      }
      var segment = new AutoSegment(id, limits, goals);
      SourceCapture capture = pointLines != null ? SOURCE_CAPTURE.get() : null;
      if (pointLines != null && capture != null && pointLines.size() == goals.size()) {
        capture.consumer().accept(segment, List.copyOf(pointLines));
      }
      return segment;
    }

    /** Turn clockwise to this point's heading. */
    public Builder clockwise() {
      last().direction = TurnDirection.CW;
      return this;
    }

    /** Turn counterclockwise to this point's heading. */
    public Builder counterClockwise() {
      last().direction = TurnDirection.CCW;
      return this;
    }

    /**
     * End the segment still moving at up to {@code metersPerSecond}, for the next segment. Only on
     * the last point.
     */
    public Builder endSpeed(double metersPerSecond) {
      checkArgument(
          Double.isFinite(metersPerSecond) && metersPerSecond > 0,
          "%s: endSpeed must be more than 0; leave it out to stop",
          id);
      last().endSpeed = metersPerSecond;
      return this;
    }

    /** How far off the heading may be when the robot passes this point, in degrees. */
    public Builder headingTolerance(double degrees) {
      checkArgument(
          Double.isFinite(degrees) && degrees >= 0, "%s: headingTolerance must be 0 or more", id);
      last().headingTolerance = Math.toRadians(degrees);
      return this;
    }

    /** Record {@code marker} when the robot passes this point; check it with passedMarker. */
    public Builder mark(Enum<?> marker) {
      last().marker = requireNonNull(marker);
      return this;
    }

    // ----- Speed limits for the whole segment (robot maximum unless set) -----
    public Builder maxAcceleration(double metersPerSecondSquared) {
      limits =
          new Limits(
              limits.maxSpeed(),
              metersPerSecondSquared,
              limits.maxBraking(),
              limits.maxAngularSpeed(),
              limits.maxAngularAcceleration());
      return this;
    }

    public Builder maxAngularAcceleration(double degreesPerSecondSquared) {
      limits =
          new Limits(
              limits.maxSpeed(),
              limits.maxAcceleration(),
              limits.maxBraking(),
              limits.maxAngularSpeed(),
              Math.toRadians(degreesPerSecondSquared));
      return this;
    }

    public Builder maxAngularSpeed(double degreesPerSecond) {
      limits =
          new Limits(
              limits.maxSpeed(),
              limits.maxAcceleration(),
              limits.maxBraking(),
              Math.toRadians(degreesPerSecond),
              limits.maxAngularAcceleration());
      return this;
    }

    public Builder maxBraking(double metersPerSecondSquared) {
      limits =
          new Limits(
              limits.maxSpeed(),
              limits.maxAcceleration(),
              metersPerSecondSquared,
              limits.maxAngularSpeed(),
              limits.maxAngularAcceleration());
      return this;
    }

    public Builder maxSpeed(double metersPerSecond) {
      limits =
          new Limits(
              metersPerSecond,
              limits.maxAcceleration(),
              limits.maxBraking(),
              limits.maxAngularSpeed(),
              limits.maxAngularAcceleration());
      return this;
    }

    /** Drive past ({@code x}, {@code y}) while turning toward the next point with a heading. */
    public Builder point(double xMeters, double yMeters) {
      return point(new Translation2d(xMeters, yMeters));
    }

    /** Drive to ({@code x}, {@code y}) facing {@code headingDegrees} there. */
    public Builder point(double xMeters, double yMeters, double headingDegrees) {
      return add(
          new Draft(new Translation2d(xMeters, yMeters), Rotation2d.fromDegrees(headingDegrees)));
    }

    /** Drive to {@code pose}, facing its heading there. */
    public Builder point(Pose2d pose) {
      return add(new Draft(pose.getTranslation(), pose.getRotation()));
    }

    /** Drive past {@code position} while turning toward the next point with a heading. */
    public Builder point(Translation2d position) {
      return add(new Draft(position, null));
    }

    /** Finish turning {@code meters} before reaching this point. */
    public Builder reachHeadingBefore(double meters) {
      checkArgument(Double.isFinite(meters), "%s: reachHeadingBefore must be a distance", id);
      last().headingOffsetMeters = -meters;
      return this;
    }

    /**
     * Write this segment's points from {@code target} (Blue side) instead of the field: the target
     * is (0, 0), +x is its heading, and headings are relative to it. Call before adding points.
     */
    public Builder relativeTo(Pose2d target) {
      checkState(points.isEmpty(), "%s: call relativeTo before adding points", id);
      frame = requireNonNull(target);
      return this;
    }

    /** Hold position at this point until the robot faces its heading. */
    public Builder waitForHeading() {
      last().gate = GatePolicy.HARD;
      return this;
    }

    /** How far from this point the robot may cut the corner, in meters (default 0.25). */
    public Builder within(double meters) {
      checkArgument(Double.isFinite(meters) && meters >= 0, "%s: within must be 0 or more", id);
      last().withinMeters = meters;
      return this;
    }

    private Builder add(Draft point) {
      points.add(point);
      SourceCapture capture = pointLines != null ? SOURCE_CAPTURE.get() : null;
      if (pointLines != null && capture != null) {
        pointLines.add(
            StackWalker.getInstance()
                .walk(frames ->
                    frames
                        .dropWhile(frame -> frame.getClassName().equals(Builder.class.getName()))
                        .findFirst()
                        .filter(frame -> frame.getClassName().equals(capture.className()))
                        .map(StackWalker.StackFrame::getLineNumber)
                        .orElse(-1)));
      }
      return this;
    }

    private Draft last() {
      checkState(!points.isEmpty(), "%s: add a point before changing it", id);
      return points.get(points.size() - 1);
    }
  }
}
