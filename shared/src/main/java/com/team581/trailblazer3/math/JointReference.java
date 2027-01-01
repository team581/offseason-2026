package com.team581.trailblazer3.math;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.Goal;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * When the robot plans to be where, and facing which way, along a whole path driven from rest:
 * translation and rotation in one time order. It is what the {@link Follower} would do with a drive
 * that responds at once.
 */
public final class JointReference {
  /**
   * One moment of the plan.
   *
   * @param progress distance along the path, in m
   * @param heading unwrapped heading, in rad
   * @param speed along the path, in m/s
   * @param acceleration along the path until the next sample, in m/s²
   * @param omega turn rate, in rad/s
   * @param alpha turn acceleration, in rad/s²
   */
  public record Sample(
      double seconds,
      double progress,
      double x,
      double y,
      double heading,
      double speed,
      double acceleration,
      double omega,
      double alpha) {
    public Pose2d pose() {
      return new Pose2d(x, y, Rotation2d.fromRadians(heading));
    }
  }

  /** The planned headings and how driving them is timed. */
  record Plan(HeadingSchedule heading, JointReference reference) {}

  /** Shares of the average turn to try starting with. */
  private static final double[] START_SHARES = {0.5, 1, 1.5};

  /** Plans closer in time than this are equally fast: the smoother turn wins. */
  private static final double SAME_TIME_SECONDS = 0.010;

  private static final double IN_PLACE_STEP_SECONDS = 0.02;

  private static double turnInPlace(
      List<Sample> samples,
      double start,
      double progress,
      double[] position,
      double from,
      double to,
      DrivetrainLimits limits) {
    var turn = new CatchUpTurn();
    turn.start(from - to, 0, limits.rotationSpeed(0), limits.rotationAccel(0));
    int steps = (int) Math.ceil(turn.seconds() / IN_PLACE_STEP_SECONDS);
    for (int i = 0; i < steps; i++) {
      double at = turn.seconds() * i / steps;
      turn.sample(at);
      samples.add(
          new Sample(
              start + at,
              progress,
              position[0],
              position[1],
              to + turn.angle(),
              0,
              0,
              turn.rate(),
              turn.acceleration()));
    }
    return start + turn.seconds();
  }

  /**
   * Times {@code baseline} and a fixed set of variations of it, and returns the one that finishes
   * first. {@code baseline} is always one of them, so the result is never slower. Takes too long
   * for the robot loop.
   */
  static Plan fastest(
      PathBuilder.Path path, List<Goal> goals, HeadingSchedule baseline, DrivetrainLimits limits) {
    var workspace = new VelocityProfiler.Workspace();
    var best = new Plan(baseline, time(path, goals, baseline, limits, workspace));
    for (double start : START_SHARES) {
      var heading = baseline.startingWith(start);
      var reference = time(path, goals, heading, limits, workspace);
      double faster = best.reference().seconds() - reference.seconds();
      if (faster > SAME_TIME_SECONDS
          || (faster > -SAME_TIME_SECONDS / 10
              && reference.peakTurn() < best.reference().peakTurn() - 1e-6)) {
        best = new Plan(heading, reference);
      }
    }
    return best;
  }

  /** Times driving {@code path} from rest while facing {@code heading}. */
  static JointReference time(
      PathBuilder.Path path,
      List<Goal> goals,
      HeadingSchedule heading,
      DrivetrainLimits limits,
      VelocityProfiler.Workspace workspace) {
    var samples = new ArrayList<Sample>();
    double terminal = path.anchors().get(goals.size() - 1);
    int n = VelocityProfiler.wholePath(path, goals, heading, limits, workspace);
    double seconds = 0;
    int node = 1;
    double[] position = new double[5];
    for (int i = 0; i < Math.max(1, n); i++) {
      double s = n == 0 ? path.length() : workspace.node(i);
      if (i > 0) {
        double ds = s - workspace.node(i - 1);
        seconds +=
            2
                * ds
                / Math.max(
                    1e-3,
                    Math.sqrt(workspace.speedSquared(i - 1))
                        + Math.sqrt(workspace.speedSquared(i)));
      }
      path.sampleInto(s, position);
      for (; node < heading.nodeCount() && heading.node(node) <= s + 1e-9; node++) {
        double from = heading.nodeAngle(node - 1);
        double to = heading.nodeAngle(node);
        if (heading.node(node) != heading.node(node - 1) || from == to) {
          continue;
        }
        seconds = turnInPlace(samples, seconds, s, position, from, to, limits);
      }
      var yaw = heading.sample(s);
      double speed = n == 0 ? 0 : Math.sqrt(workspace.speedSquared(i));
      double acceleration =
          i + 1 < n
              ? (workspace.speedSquared(i + 1) - workspace.speedSquared(i))
                  / (2 * (workspace.node(i + 1) - s))
              : 0;
      samples.add(
          new Sample(
              seconds,
              s,
              position[0],
              position[1],
              yaw.angle(),
              speed,
              acceleration,
              yaw.slope() * speed,
              yaw.curvature() * speed * speed + yaw.slope() * acceleration));
      if (s >= terminal - 1e-9 && node >= heading.nodeCount()) {
        break;
      }
    }
    return new JointReference(samples);
  }

  private final ImmutableList<Sample> samples;
  private final double peakTurn;

  private JointReference(List<Sample> samples) {
    this.samples = ImmutableList.copyOf(samples);
    peakTurn = samples.stream().mapToDouble(sample -> Math.abs(sample.alpha())).max().orElse(0);
  }

  /** The plan at {@code seconds} after the robot starts, clamped to its start and end. */
  public Sample at(double seconds) {
    int low = 0;
    int high = samples.size() - 1;
    if (seconds >= samples.get(high).seconds()) {
      return samples.get(high);
    }
    while (high - low > 1) {
      int middle = (low + high) / 2;
      if (samples.get(middle).seconds() <= seconds) {
        low = middle;
      } else {
        high = middle;
      }
    }
    var a = samples.get(low);
    var b = samples.get(high);
    double width = b.seconds() - a.seconds();
    double t = width <= 1e-9 ? 0 : MathUtil.clamp((seconds - a.seconds()) / width, 0, 1);
    return new Sample(
        a.seconds() + t * width,
        MathUtil.interpolate(a.progress(), b.progress(), t),
        MathUtil.interpolate(a.x(), b.x(), t),
        MathUtil.interpolate(a.y(), b.y(), t),
        MathUtil.interpolate(a.heading(), b.heading(), t),
        MathUtil.interpolate(a.speed(), b.speed(), t),
        a.acceleration(),
        MathUtil.interpolate(a.omega(), b.omega(), t),
        a.alpha());
  }

  public ImmutableList<Sample> samples() {
    return samples;
  }

  /** How long the drive takes, not counting settling and gates. */
  public double seconds() {
    return samples.get(samples.size() - 1).seconds();
  }

  private double peakTurn() {
    return peakTurn;
  }

  /** Planned speeds at {@code count} evenly spaced places along a path {@code length} long. */
  double[] speeds(double length, int count) {
    var speeds = new double[count];
    int next = 0;
    for (int i = 0; i < count; i++) {
      double progress = count == 1 ? 0 : length * i / (count - 1);
      while (next < samples.size() - 1 && samples.get(next).progress() < progress) {
        next++;
      }
      var after = samples.get(next);
      var before = samples.get(Math.max(0, next - 1));
      double width = after.progress() - before.progress();
      double t = width <= 1e-9 ? 1 : MathUtil.clamp((progress - before.progress()) / width, 0, 1);
      speeds[i] = MathUtil.interpolate(before.speed(), after.speed(), t);
    }
    return speeds;
  }
}
