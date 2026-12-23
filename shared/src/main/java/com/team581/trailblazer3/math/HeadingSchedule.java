package com.team581.trailblazer3.math;

import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import com.team581.trailblazer3.HeadingPlan.TurnDirection;
import edu.wpi.first.math.MathUtil;
import java.util.ArrayList;
import java.util.List;

/**
 * The heading at every distance along a path: a smooth curve through each goal's heading. Two
 * headings at the same distance make a jump, which the robot turns through in place.
 */
public final class HeadingSchedule {
  /** Where along the path goal {@code goal}'s heading is reached. */
  public record Anchor(int goal, double progress, double angle, HeadingPlan plan) {}

  public record Sample(double angle, double slope, double curvature) {}

  /** A directed turn that starts this close to its heading is already done. */
  private static final double ALREADY_THERE_RADIANS = Math.toRadians(2);

  /** Anchors closer together than this share one distance: the robot turns there in place. */
  private static final double SAME_PLACE_METERS = 1e-6;

  /**
   * Builds the schedule for a robot facing {@code initialAngle} at the start of {@code path}. Field
   * obstacles never change it; {@link com.team581.trailblazer3.field.PathClipCheck} reports where
   * it touches one.
   */
  public static HeadingSchedule build(
      PathBuilder.Path path, List<Goal> goals, double initialAngle) {
    return build(path, goals, 0, initialAngle);
  }

  /**
   * Builds the schedule for the rest of {@code path} from {@code from}, facing {@code initialAngle}
   * there. Headings whose anchors are already behind are finished and don't turn the robot back.
   */
  public static HeadingSchedule build(
      PathBuilder.Path path, List<Goal> goals, double from, double initialAngle) {
    var anchors = new ArrayList<Anchor>();
    double terminal = path.anchors().get(goals.size() - 1);
    double previous = 0;
    double angle = initialAngle;
    for (int i = 0; i < goals.size(); i++) {
      var goal = goals.get(i);
      var plan = goal.heading();
      if (plan == null) {
        continue;
      }
      double progress =
          MathUtil.clamp(path.anchors().get(i) + plan.offsetMeters(), previous, terminal);
      previous = progress;
      if (progress < from && i < goals.size() - 1) {
        continue;
      }
      angle += turnDelta(angle, goal.pose().getRotation().getRadians(), plan.direction());
      anchors.add(new Anchor(i, Math.max(from, progress), angle, plan));
    }
    return new HeadingSchedule(from, initialAngle, anchors);
  }

  public static double turnDelta(double from, double target, TurnDirection direction) {
    double diff = MathUtil.angleModulus(target - from);
    if (Math.abs(diff) <= ALREADY_THERE_RADIANS) {
      return diff;
    }
    if (direction == TurnDirection.CW && diff > 0) {
      return diff - 2 * Math.PI;
    }
    if (direction == TurnDirection.CCW && diff < 0) {
      return diff + 2 * Math.PI;
    }
    return diff;
  }

  private final List<Anchor> anchors;
  private final double[] s;
  private final double[] angle;
  private final double[] slope;
  private final boolean[] holdAfter;
  private final double startShare;

  private HeadingSchedule(double start, double initial, List<Anchor> anchors) {
    this(start, initial, anchors, 0);
  }

  private HeadingSchedule(double start, double initial, List<Anchor> anchors, double startShare) {
    this.startShare = startShare;
    this.anchors = List.copyOf(anchors);
    s = new double[anchors.size() + 1];
    angle = new double[s.length];
    slope = new double[s.length];
    holdAfter = new boolean[s.length];
    s[0] = start;
    angle[0] = initial;
    for (int i = 1; i < s.length; i++) {
      var anchor = anchors.get(i - 1);
      s[i] = anchor.progress() - s[i - 1] <= SAME_PLACE_METERS ? s[i - 1] : anchor.progress();
      angle[i] = anchor.angle();
      // Compare the authored angles before smoothing moves them within their tolerances.
      holdAfter[i] = i < anchors.size() && Math.abs(anchor.angle() - anchors.get(i).angle()) < 1e-9;
    }
    for (int sweep = 0; sweep < 12; sweep++) {
      updateSlopes();
      for (int i = s.length - 2; i > 0; i--) {
        var anchor = anchors.get(i - 1);
        var next = anchors.get(i);
        if (isJump(i)
            || (i == 1 && Math.abs(anchor.angle() - initial) < 1e-9)
            || anchor.plan().direction() != TurnDirection.SHORTEST
            || next.plan().direction() != TurnDirection.SHORTEST) {
          continue;
        }
        double left = s[i] - s[i - 1];
        double right = s[i + 1] - s[i];
        double idealFromLeft = angle[i - 1] + (slope[i - 1] + slope[i]) * left / 2;
        double idealFromRight = angle[i + 1] - (slope[i] + slope[i + 1]) * right / 2;
        double weight = 1 / (1 + Math.pow(right / left, 3));

        double tolerance = anchor.plan().toleranceRadians();
        double margin = Math.min(0.82 * tolerance, Math.max(0, tolerance - Math.toRadians(1.7)));
        angle[i] =
            MathUtil.clamp(
                MathUtil.interpolate(idealFromLeft, idealFromRight, weight),
                anchor.angle() - margin,
                anchor.angle() + margin);
      }
    }
    updateSlopes();
  }

  /** Every goal heading on this schedule, in order. */
  public List<Anchor> anchors() {
    return anchors;
  }

  public double end() {
    return s[s.length - 1];
  }

  /** The heading at {@code progress}; where the robot turns in place, the one it turns to. */
  public Sample sample(double progress) {
    if (progress >= end()) {
      return new Sample(angle[angle.length - 1], 0, 0);
    }
    if (progress < start()) {
      return new Sample(angle[0], 0, 0);
    }
    int i = 0;
    while (progress >= s[i + 1]) {
      i++;
    }
    double width = s[i + 1] - s[i];
    double ds = progress - s[i];
    double average = (angle[i + 1] - angle[i]) / width;
    double b = (3 * average - 2 * slope[i] - slope[i + 1]) / width;
    double c = (-2 * average + slope[i] + slope[i + 1]) / (width * width);
    return new Sample(
        angle[i] + ds * (slope[i] + ds * (b + ds * c)),
        slope[i] + ds * (2 * b + 3 * ds * c),
        2 * b + 6 * ds * c);
  }

  public double start() {
    return s[0];
  }

  /** Whether node {@code i} touches a turn in place, so the curve starts or ends flat there. */
  private boolean isJump(int i) {
    return s[i] == s[i - 1] || s[i + 1] == s[i];
  }

  /** The next node after {@code progress} where the turn stops, reverses, or slows to hold. */
  private int nextRest(double progress) {
    int next = 1;
    while (next < s.length - 1
        && (s[next] <= progress || (Math.abs(slope[next]) > 1e-9 && !holdAfter[next]))) {
      next++;
    }
    return Math.min(next, s.length - 1);
  }

  private void updateSlopes() {
    if (s.length > 1 && s[1] > s[0]) {
      slope[0] = startShare * (angle[1] - angle[0]) / (s[1] - s[0]);
    }
    for (int i = 1; i < s.length - 1; i++) {
      if (isJump(i) || anchors.get(i - 1).plan().gate() == HeadingPlan.GatePolicy.HARD) {
        // The robot may have to stop here, so the turn does too.
        slope[i] = 0;
        continue;
      }
      double left = (angle[i] - angle[i - 1]) / (s[i] - s[i - 1]);
      double right = (angle[i + 1] - angle[i]) / (s[i + 1] - s[i]);
      slope[i] = left * right > 0 ? 2 * left * right / (left + right) : 0;
    }
  }

  void constrain(
      double progress,
      PathBuilder.Path path,
      DrivetrainLimits limits,
      double[] budget,
      double[] geometry) {
    if (progress < start() || progress > end()) {
      return;
    }
    var yaw = sample(progress);
    double gradient = Math.abs(yaw.slope());
    double left = sample(progress - 1e-7).curvature();
    double right = sample(progress + 1e-7).curvature();
    double curvature = Math.max(Math.abs(left), Math.abs(right));
    if (gradient < 1e-9 && curvature < 1e-9) {
      return;
    }
    path.sampleInto(progress, geometry);
    double cos = Math.cos(yaw.angle());
    double sin = Math.sin(yaw.angle());
    double tangentX = geometry[2] * cos + geometry[3] * sin;
    double tangentY = geometry[3] * cos - geometry[2] * sin;
    for (var module : limits.robot().modulePositionsMeters()) {
      double x = tangentX - yaw.slope() * module.getY();
      double y = tangentY + yaw.slope() * module.getX();
      budget[0] = Math.min(budget[0], limits.maxWheelSpeed() / Math.hypot(x, y));
    }
    if (gradient > 1e-9) {
      budget[0] = Math.min(budget[0], limits.maxOmega() / gradient);
    }
    if (curvature > 1e-9) {
      budget[0] = Math.min(budget[0], Math.sqrt(limits.maxAlpha() / curvature));
    }
    budget[2] = yaw.slope();
    budget[3] = left;
    budget[4] = right;
    budget[5] = yaw.angle();
  }

  double node(int index) {
    return s[index];
  }

  double nodeAngle(int index) {
    return angle[index];
  }

  int nodeCount() {
    return s.length;
  }

  /** The heading where the turn under way at {@code progress} next comes to rest. */
  double restAngle(double progress) {
    return angle[nextRest(progress)];
  }

  /** How much the heading still changes per meter at {@link #restAngle}. */
  double restSlope(double progress) {
    return Math.abs(slope[nextRest(progress)]);
  }

  /**
   * The same headings, but turning already while the robot speeds up. The robot is slow there, so
   * the rest of the turn is less sharp. The turn still ends flat, so it and the drive settle
   * together.
   *
   * @param share how much of the first turn's average heading change per meter to start with
   */
  HeadingSchedule startingWith(double share) {
    return new HeadingSchedule(s[0], angle[0], anchors, share);
  }
}
