package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static com.google.common.base.Preconditions.checkState;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.HeadingPlan.GatePolicy;
import com.team581.trailblazer3.HeadingPlan.TurnDirection;
import com.team581.trailblazer3.field.FieldGeometry;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.HashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.BiConsumer;
import java.util.function.Supplier;
import java.util.function.UnaryOperator;
import java.util.stream.IntStream;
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
          i >= goals.size() - 1 || goal.passType() == Goal.PassType.THROUGH,
          "%s: only the last point can be a stopAt or finishThrough",
          id);
      checkArgument(
          i != goals.size() - 1 || goal.passType() != Goal.PassType.THROUGH,
          "%s: end with stopAt or finishThrough",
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
   * Builds a segment one point at a time. {@code through} drives past a point, {@code stopAt}
   * settles at one, and {@code finishThrough} ends the segment still moving. Calls like {@code
   * within}, {@code face}, and {@code mark} change the point added just before them.
   */
  public static final class Builder {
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

    private final String id;
    private Limits limits = Limits.ROBOT_MAXIMUM;
    private final List<Goal> goals = new ArrayList<>();
    private int waitIndex = -1;
    private final @Nullable List<Integer> goalLines =
        SOURCE_CAPTURE.get() == null ? null : new ArrayList<>();

    Builder(String id) {
      this.id = id;
    }

    // ----- Points -----

    /** The same auto align path placed at each named target, in order. */
    public List<AlignPath> alignAt(Map<String, Pose2d> targets) {
      return targets.entrySet().stream()
          .map(target ->
              alignAt(
                  target.getKey(),
                  id + "-" + target.getKey().toLowerCase(Locale.ROOT),
                  target.getValue()))
          .toList();
    }

    /**
     * An auto align path to {@code target} (Blue side). The points are written from the target: it
     * is the origin, and +x is the way the robot faces when it gets there.
     */
    public AlignPath alignAt(Pose2d target) {
      return alignAt(id, id, target);
    }

    public AutoSegment build() {
      checkState(waitIndex < 0, "%s: waitAt is only for auto align (use alignAt)", id);
      return build(id, IntStream.range(0, goals.size()).boxed().toList(), UnaryOperator.identity());
    }

    /** Turn clockwise to this point's heading. */
    public Builder clockwise() {
      return change(
          goal -> goal.withHeading(goal.headingToChange().withDirection(TurnDirection.CW)));
    }

    /** Turn counterclockwise to this point's heading. */
    public Builder counterClockwise() {
      return change(
          goal -> goal.withHeading(goal.headingToChange().withDirection(TurnDirection.CCW)));
    }

    /** Face {@code degrees} (field heading, counterclockwise from +X). */
    public Builder face(double degrees) {
      return change(goal -> goal.withHeading(HeadingPlan.to(Rotation2d.fromDegrees(degrees))));
    }

    /** Aim the rear shooter at the Hub. */
    public Builder faceHub() {
      return change(goal ->
          goal.withHeading(
              HeadingPlan.of(
                  new HeadingPlan.Target.Point(
                      FieldUtil.BLUE_HUB_TRANSLATION, Rotation2d.k180deg))));
    }

    /** End the segment at {@code pose} still moving at {@code speed} m/s, for the next segment. */
    public Builder finishThrough(Pose2d pose, double speed) {
      return add(Goal.finishThrough(pose, speed));
    }

    /** End the segment at {@code point} still moving at {@code speed} m/s. */
    public Builder finishThrough(Translation2d point, double speed) {
      return add(Goal.finishThrough(point, speed));
    }

    // ----- Changes to the last point -----

    /** How far off the heading may be when the robot passes this point, in degrees. */
    public Builder headingTolerance(double degrees) {
      return change(goal -> {
        checkState(
            goal.passType() == Goal.PassType.THROUGH
                && goal.heading() != null
                && goal.heading().target() instanceof HeadingPlan.Target.Fixed,
            "%s: headingTolerance only works on a through point with a heading",
            id);
        return goal.withHeading(goal.heading().withTolerance(Rotation2d.fromDegrees(degrees)));
      });
    }

    /** Record {@code marker} when the robot passes this point; check it with passedMarker. */
    public Builder mark(Enum<?> marker) {
      return change(goal -> goal.withMarker(marker));
    }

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

    /** Finish turning {@code meters} before reaching this point. */
    public Builder reachHeadingBefore(double meters) {
      return change(goal -> goal.withHeading(goal.headingToChange().withOffset(-meters)));
    }

    /** Stop at ({@code x}, {@code y}) facing {@code headingDegrees}. */
    public Builder stopAt(double xMeters, double yMeters, double headingDegrees) {
      return stopAt(new Pose2d(xMeters, yMeters, Rotation2d.fromDegrees(headingDegrees)));
    }

    // ----- Speed limits for the whole segment (robot maximum unless set) -----

    /** Stop at {@code pose}. */
    public Builder stopAt(Pose2d pose) {
      return add(Goal.stop(pose));
    }

    /** Stop at {@code point}, facing 0° unless you add {@code face} or {@code faceHub}. */
    public Builder stopAt(Translation2d point) {
      return add(Goal.stop(new Pose2d(point, Rotation2d.kZero)));
    }

    /** Drive past ({@code x}, {@code y}) without changing the heading plan. */
    public Builder through(double xMeters, double yMeters) {
      return through(new Translation2d(xMeters, yMeters));
    }

    /** Drive past {@code pose}, turning toward its heading. */
    public Builder through(Pose2d pose) {
      return add(Goal.through(pose));
    }

    /** Drive past {@code point} without changing the heading plan. */
    public Builder through(Translation2d point) {
      return add(Goal.through(point));
    }

    // ----- Finish -----

    /**
     * Auto align only: stop here and wait until the mechanism is ready. Skipped when it is already
     * ready.
     */
    public Builder waitAt(double xMeters, double yMeters, double headingDegrees) {
      checkState(waitIndex < 0, "%s: an align path can only wait once", id);
      stopAt(xMeters, yMeters, headingDegrees);
      waitIndex = goals.size() - 1;
      return this;
    }

    /** Hold position at this point until the robot faces its heading. */
    public Builder waitForHeading() {
      return change(goal -> goal.withHeading(goal.headingToChange().withGate(GatePolicy.HARD)));
    }

    /** How far from a through point the robot may cut the corner, in meters (default 0.25). */
    public Builder within(double meters) {
      return change(goal -> goal.withWithin(meters));
    }

    private Builder add(Goal goal) {
      goals.add(goal);
      SourceCapture capture = goalLines != null ? SOURCE_CAPTURE.get() : null;
      if (goalLines != null && capture != null) {
        goalLines.add(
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

    private AlignPath alignAt(String name, String pathId, Pose2d target) {
      UnaryOperator<Goal> place = goal -> goal.placedAt(target);
      var all = IntStream.range(0, goals.size()).boxed().toList();
      if (waitIndex < 0) {
        var direct = build(pathId, all, place);
        return new AlignPath(name, target, direct, direct, direct);
      }
      return new AlignPath(
          name,
          target,
          build(pathId, all.stream().filter(i -> i != waitIndex).toList(), place),
          build(pathId + "-to-wait", all.subList(0, waitIndex + 1), place),
          build(pathId + "-from-wait", all.subList(waitIndex + 1, all.size()), place));
    }

    private AutoSegment build(String segmentId, List<Integer> indexes, UnaryOperator<Goal> place) {
      var segment =
          new AutoSegment(segmentId, limits, indexes.stream().map(goals::get).map(place).toList());
      SourceCapture capture = goalLines != null ? SOURCE_CAPTURE.get() : null;
      if (goalLines != null && capture != null && goalLines.size() == goals.size()) {
        capture.consumer().accept(segment, indexes.stream().map(goalLines::get).toList());
      }
      return segment;
    }

    private Builder change(UnaryOperator<Goal> change) {
      checkState(!goals.isEmpty(), "%s: add a point before changing it", id);
      int last = goals.size() - 1;
      goals.set(last, change.apply(goals.get(last)));
      return this;
    }
  }
}
