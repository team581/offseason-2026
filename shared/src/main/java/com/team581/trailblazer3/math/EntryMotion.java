package com.team581.trailblazer3.math;

import static com.team581.trailblazer3.math.DrivetrainLimits.responseDelaySeconds;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;

/**
 * How the robot gets from the velocity it has to one that points at a segment's first point, where
 * the segment's path starts.
 *
 * <p>A path is only a shape, so it can't say how to turn a velocity around: driving away from the
 * first point, the robot has to come back over the ground it is still covering. This works in
 * velocity instead. The quickest way between two velocities is a straight line at full traction, so
 * the robot pushes in one direction the whole time and never stops on the way unless the line goes
 * through zero. A robot at rest, or already driving at the first point, has nothing to change and
 * starts on the path.
 *
 * <p>A robot that starts closer to the first point than it has to pass it doesn't go back to it: it
 * may join the line to the next point further along, see {@link #goals}.
 *
 * <p>It is quick enough to plan on the robot loop. The robot starts right away while the path is
 * planned on another thread from {@link #pathStart}. If the path isn't ready by then, the robot
 * keeps going toward the first point, which is where the path goes too.
 */
final class EntryMotion {
  /** How long, and how far, speeding up from rest to each of a row of speeds takes. */
  private static final class SpeedingUp {
    private final double top;
    private final double[] seconds = new double[SPEEDS + 1];
    private final double[] meters = new double[SPEEDS + 1];

    SpeedingUp(DrivetrainLimits limits) {
      top = limits.maxSpeed();
      double step = top / SPEEDS;
      for (int i = 0; i < SPEEDS; i++) {
        double middle = (i + 0.5) * step;
        double dt =
            step / Math.min(TRACTION_SHARE * limits.friction(), limits.acceleration(middle));
        seconds[i + 1] = seconds[i] + dt;
        meters[i + 1] = meters[i] + middle * dt;
      }
    }

    private double at(double[] table, double speed) {
      double index = MathUtil.clamp(speed / top * SPEEDS, 0, SPEEDS);
      int i = Math.min(SPEEDS - 1, (int) index);
      return MathUtil.interpolate(table[i], table[i + 1], index - i);
    }

    /**
     * Seconds to drive {@code distance} from speed {@code from} to {@code to}, which has to be
     * possible.
     */
    double seconds(double from, double to, double distance, double braking) {
      double low = Math.max(from, to);
      double high = top;
      for (int i = 0; i < 12 && low < high; i++) {
        double peak = (low + high) / 2;
        double needed =
            at(meters, peak) - at(meters, from) + (peak * peak - to * to) / (2 * braking);
        if (needed <= distance) {
          low = peak;
        } else {
          high = peak;
        }
      }
      double moving = at(meters, low) - at(meters, from) + (low * low - to * to) / (2 * braking);
      return at(seconds, low)
          - at(seconds, from)
          + (low - to) / braking
          + Math.max(0, distance - moving) / Math.max(low, 1e-3);
    }
  }

  /** Share of the friction limit to use, so small corrections don't make the wheels slip. */
  private static final double TRACTION_SHARE = 0.97;

  /** Speeds to try reaching at the end, as steps between stopped and the top speed. */
  private static final int SPEED_STEPS = 6;

  /** The same for joining further along, to keep the robot loop quick. */
  private static final int JOIN_SPEED_STEPS = 2;

  /** Steps in the table of how long speeding up takes. */
  private static final int SPEEDS = 16;

  /** Rounds of re-aiming at the first point from where the last round ended. */
  private static final int AIM_ROUNDS = 8;

  /** Aimed close enough that the path's own steering covers the rest. */
  private static final double AIM_TOLERANCE_METERS = 0.01;

  /** A leg shorter than this has no direction worth reaching a speed in. */
  private static final double SHORT_LEG_METERS = 0.05;

  /** Room left before the first point for the path's corner, while waiting for the path. */
  private static final double CORNER_ROOM_METERS = 0.30;

  /** Estimates this close are the same. */
  private static final double TIE_SECONDS = 0.03;

  /** Seconds of driving straight at a corner before it, so the robot is on its line by then. */
  private static final double LINE_UP_SECONDS = 0.20;

  /** Slower than this, the robot stands still. */
  private static final double STANDING_STILL = 0.05;

  /** A velocity reached this soon was already aimed at the first point. */
  private static final double ALREADY_AIMED_SECONDS = 0.10;

  /** Share of the top speed the follower steers back to its path with. */
  private static final double STEER_BACK_SHARE = 0.30;

  /** Overshooting the first corner by less than this isn't worth turning around for. */
  private static final double SMALL_OVERSHOOT_METERS = 0.10;

  private static final double MAX_SECONDS = 3;

  /** Where to try joining the line after a point already passed, as a share of its length. */
  private static final double JOIN_SHARE = 0.5;

  /** The most points at the start of a segment to count as passed. */
  private static final int MOST_PASSED = 2;

  private static Goal at(Goal goal, Translation2d position) {
    return new Goal(
        new Pose2d(position, goal.pose().getRotation()),
        goal.passType(),
        goal.withinMeters(),
        goal.passSpeed(),
        goal.maxOverrunMeters(),
        goal.finishTolerance(),
        goal.marker(),
        goal.heading());
  }

  /** Whether being this close to {@code goal} is all the segment asks for. */
  private static boolean isPassed(Goal goal, Translation2d position) {
    return goal.passType() == Goal.PassType.THROUGH
        && goal.pose().getTranslation().getDistance(position) <= goal.withinMeters()
        && (goal.heading() == null || goal.heading().gate() != HeadingPlan.GatePolicy.HARD);
  }

  /**
   * Plans the entry to the first of {@code goals}.
   *
   * @param limits what the path is limited to
   * @param entryLimits what the entry is limited to
   * @param period loop time, in seconds
   */
  private static EntryMotion planTo(
      Pose2d pose,
      ChassisSpeeds speeds,
      List<Goal> goals,
      DrivetrainLimits limits,
      DrivetrainLimits entryLimits,
      double period,
      SpeedingUp speedingUp,
      int speedSteps) {
    var velocity = new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double delay = responseDelaySeconds(limits.lag(), period);
    double omega = speeds.omegaRadiansPerSecond;
    var heading =
        pose.getRotation()
            .plus(
                Rotation2d.fromRadians(
                    omega * delay + omega * Math.abs(omega) / (2 * limits.maxAlpha())));

    // Keep the speed the robot has if it already drives at the first point or stands still.
    var best =
        new EntryMotion(
            pose.getTranslation(), velocity, heading, goals, limits, entryLimits, delay);
    double current = velocity.getNorm();
    if (current <= STANDING_STILL) {
      best.seconds = best.aim(0, period, speedingUp);
      return best;
    }
    double bestSeconds = best.aim(Math.min(limits.maxSpeed(), current), period, speedingUp);
    if (Double.isFinite(bestSeconds)
        && best.changing <= ALREADY_AIMED_SECONDS
        && best.overshoot <= SMALL_OVERSHOOT_METERS) {
      best.seconds = bestSeconds;
      return best;
    }
    for (int i = 0; i <= speedSteps; i++) {
      var entry =
          new EntryMotion(
              pose.getTranslation(), velocity, heading, goals, limits, entryLimits, delay);
      double seconds = entry.aim(limits.maxSpeed() * i / speedSteps, period, speedingUp);
      // Stopping first always works, even if nothing says how long the path takes. Ties go to the
      // faster one: it is already up to speed when the path takes over.
      if ((i == 0 && !Double.isFinite(bestSeconds)) || seconds < bestSeconds + TIE_SECONDS) {
        best = entry;
        bestSeconds = Math.min(bestSeconds, seconds);
      }
    }
    var straight =
        new EntryMotion(
            pose.getTranslation(), velocity, heading, goals, limits, entryLimits, delay);
    best.seconds = bestSeconds;
    straight.seconds = straight.startOnPath(speedingUp);
    return straight.seconds + TIE_SECONDS < bestSeconds ? straight : best;
  }

  /**
   * Plans the entry for a robot at {@code pose} commanded to move at {@code speeds}, to whichever
   * place it can start the segment at soonest.
   *
   * @param limits what the path is limited to
   * @param entryLimits what the entry is limited to
   * @param period loop time, in seconds
   */
  static EntryMotion plan(
      Pose2d pose,
      ChassisSpeeds speeds,
      List<Goal> goals,
      DrivetrainLimits limits,
      DrivetrainLimits entryLimits,
      double period) {
    var speedingUp = new SpeedingUp(limits);
    var best = planTo(pose, speeds, goals, limits, entryLimits, period, speedingUp, SPEED_STEPS);
    var position = pose.getTranslation();
    for (int i = 0; i < Math.min(MOST_PASSED, goals.size() - 1); i++) {
      if (!isPassed(goals.get(i), position)) {
        break;
      }
      var from = goals.get(i).pose().getTranslation();
      var to = goals.get(i + 1).pose().getTranslation();
      var joined = new ArrayList<>(goals.subList(i, goals.size()));
      joined.set(0, at(goals.get(i), from.interpolate(to, JOIN_SHARE)));
      var entry =
          planTo(pose, speeds, joined, limits, entryLimits, period, speedingUp, JOIN_SPEED_STEPS);
      if (entry.seconds + TIE_SECONDS < best.seconds) {
        best = entry;
        best.before = goals.subList(0, i);
      }
      if (goals.get(i).heading() != null) {
        // Dropping it would drop its turn too.
        break;
      }
    }
    return best;
  }

  private final Translation2d origin;
  private final Translation2d initial;
  private final Rotation2d heading;
  private final List<Goal> goals;
  private final DrivetrainLimits limits;
  private final DrivetrainLimits entryLimits;
  private final double delay;
  private final Translation2d first;

  /** The velocity to end with. */
  private Translation2d goal = Translation2d.kZero;

  /** Which way the path leaves, once the velocity is reached. */
  private Translation2d direction = Translation2d.kZero;

  private Translation2d pathStart;

  /** Points already passed, before {@link #goals}. */
  private List<Goal> before = ImmutableList.of();

  /** About how long the whole segment takes, in seconds. Infinite if there is no estimate. */
  private double seconds;

  /** How long reaching the velocity takes, in seconds. */
  private double changing;

  /** How far the robot goes past the first corner because it can't slow down in time, in meters. */
  private double overshoot;

  /** How far the robot drifts off the path before it follows it, in meters. */
  private double drift;

  // Where the entry is now: the velocity to command, and where the robot is following it.
  private double commandX;
  private double commandY;
  private double robotX;
  private double robotY;
  private double x;
  private double y;
  private boolean finished;

  private EntryMotion(
      Translation2d origin,
      Translation2d initial,
      Rotation2d heading,
      List<Goal> goals,
      DrivetrainLimits limits,
      DrivetrainLimits entryLimits,
      double delay) {
    this.origin = origin;
    this.initial = initial;
    this.heading = heading;
    this.goals = goals;
    this.limits = limits;
    this.entryLimits = entryLimits;
    this.delay = delay;
    first = goals.get(0).pose().getTranslation();
    pathStart = origin;
    restart();
  }

  /** The acceleration every wheel has traction for from the commanded velocity along (ux, uy). */
  private double acceleration(double ux, double uy) {
    double most =
        Math.min(TRACTION_SHARE * entryLimits.friction(), entryLimits.accelerationCeiling());
    double speed = Math.hypot(commandX, commandY);
    if (speed < 1e-6) {
      return most;
    }
    double along = (ux * commandX + uy * commandY) / speed;
    if (along < -1e-3) {
      return Math.min(most, entryLimits.braking() / -along);
    }
    return along > 1e-3 ? Math.min(most, entryLimits.acceleration(speed) / along) : most;
  }

  /**
   * Aims to reach {@code speed} toward the first point, which moves the place it is aimed from, and
   * back again until both agree. Returns about how many seconds the segment then takes, or infinity
   * if it can't be done.
   */
  private double aim(double speed, double period, SpeedingUp speedingUp) {
    var from = origin;
    double seconds = 0;
    double missed = Double.POSITIVE_INFINITY;
    for (int i = 0; i < AIM_ROUNDS && missed > AIM_TOLERANCE_METERS; i++) {
      var leg = first.minus(from);
      double length = leg.getNorm();
      direction = length > SHORT_LEG_METERS ? leg.div(length) : Translation2d.kZero;
      goal = direction.times(speed);
      restart();
      seconds = 0;
      while (!finished && seconds < MAX_SECONDS) {
        advance(period);
        seconds += period;
      }
      // The robot is still catching up with the command, so it ends up on a line this far back.
      from = new Translation2d(x - (commandX - robotX) * delay, y - (commandY - robotY) * delay);
      missed = Math.abs(first.minus(from).cross(direction));
      if (direction.dot(first.minus(from)) < 0) {
        missed = Double.POSITIVE_INFINITY;
      }
      if (speed == 0) {
        missed = 0;
      }
    }
    pathStart = from;
    changing = seconds;
    var leg = first.minus(from);
    double length = leg.getNorm();
    if (speed == 0) {
      direction = length > SHORT_LEG_METERS ? leg.div(length) : Translation2d.kZero;
    } else if (missed > 2 * AIM_TOLERANCE_METERS || length <= SHORT_LEG_METERS) {
      return Double.POSITIVE_INFINITY;
    }
    restart();
    return seconds + remainingSeconds(speed, length, seconds > ALREADY_AIMED_SECONDS, speedingUp);
  }

  /** One loop of changing the velocity. */
  private void change(double dt) {
    double dx = goal.getX() - commandX;
    double dy = goal.getY() - commandY;
    double left = Math.hypot(dx, dy);
    double step = left > 1e-9 ? acceleration(dx / left, dy / left) * dt : 0;
    if (left <= step + 1e-9) {
      commandX = goal.getX();
      commandY = goal.getY();
      finished = true;
    } else {
      commandX += dx / left * step;
      commandY += dy / left * step;
    }
  }

  /** One loop of driving at the first point while the path isn't ready. */
  private void drive(double dt) {
    double speed = commandX * direction.getX() + commandY * direction.getY();
    double room =
        (first.getX() - x) * direction.getX()
            + (first.getY() - y) * direction.getY()
            - speed * delay
            - CORNER_ROOM_METERS;
    var plan = goals.get(0).heading();
    if (plan != null && plan.gate() == HeadingPlan.GatePolicy.HARD) {
      room += Math.min(0, plan.offsetMeters());
    }
    double slowest = Math.max(0, speed - limits.braking() * dt);
    double fastest = speed + acceleration(direction.getX(), direction.getY()) * dt;
    double target =
        Math.min(limits.maxSpeed(), Math.sqrt(2 * limits.braking() * Math.max(0, room)));
    double next = MathUtil.clamp(target, slowest, fastest);
    commandX = direction.getX() * next;
    commandY = direction.getY() * next;
  }

  /** About how long the path takes from {@link #pathStart}, starting at {@code speed}. */
  private double remainingSeconds(
      double speed, double length, boolean turned, SpeedingUp speedingUp) {
    double top = limits.maxSpeed();
    double braking = Math.min(limits.braking(), limits.friction());
    var last = goals.get(goals.size() - 1);
    double end = last.passType() == Goal.PassType.STOP ? 0 : Math.min(top, last.passSpeed());
    if (goals.size() == 1) {
      if (speed * speed > end * end + 2 * braking * length) {
        // Can't stop in time.
        return Double.POSITIVE_INFINITY;
      }
      return speedingUp.seconds(speed, end, length, braking);
    }
    double rest = 0;
    for (int i = 1; i < goals.size(); i++) {
      rest +=
          goals
              .get(i)
              .pose()
              .getTranslation()
              .getDistance(goals.get(i - 1).pose().getTranslation());
    }
    // The first corner, as an arc that passes as far from the point as it may.
    double corner = Math.min(top, goals.get(0).passSpeed());
    var next = goals.get(1).pose().getTranslation().minus(first);
    double turn =
        length > SHORT_LEG_METERS && next.getNorm() > 1e-6
            ? Math.acos(
                MathUtil.clamp(first.minus(pathStart).dot(next) / (length * next.getNorm()), -1, 1))
            : 0;
    if (Math.PI - turn < 1e-2) {
      return Double.POSITIVE_INFINITY;
    }
    if (turned
        && speed > 0
        && turn > 0.1
        && length < CORNER_ROOM_METERS + speed * LINE_UP_SECONDS) {
      return Double.POSITIVE_INFINITY;
    }
    if (turn > 1e-3) {
      double shortest = Math.min(length, next.getNorm()) / 2;
      double radius =
          Math.min(
              goals.get(0).withinMeters() / (1 / Math.cos(turn / 2) - 1),
              shortest / Math.tan(turn / 2));
      corner = Math.min(corner, Math.sqrt(limits.lateral() * radius));
    }
    corner = Math.min(corner, Math.sqrt(end * end + 2 * braking * rest));
    // Too fast to slow down in time, the robot overshoots the corner and has to come back.
    double slowest = Math.sqrt(Math.max(0, speed * speed - 2 * braking * length));
    double wide = Math.max(0, slowest - corner);
    corner = Math.max(corner, slowest);
    overshoot = wide * wide / (2 * braking);
    return wide / braking
        + 2 * Math.sqrt(overshoot / limits.friction())
        + speedingUp.seconds(speed, corner, length, braking)
        + speedingUp.seconds(corner, end, rest, braking);
  }

  private void restart() {
    commandX = initial.getX();
    commandY = initial.getY();
    robotX = commandX;
    robotY = commandY;
    x = origin.getX();
    y = origin.getY();
    finished = goal.getDistance(initial) <= STANDING_STILL;
  }

  /**
   * Starts on the path right away and lets it steer the robot back from where the speed it has
   * across the path carries it. Close to the first point and roughly driving at it, there is no
   * room to aim at the point, only to nearly stop before it. Returns about how many seconds the
   * segment takes, or infinity if the robot isn't getting closer.
   */
  private double startOnPath(SpeedingUp speedingUp) {
    var leg = first.minus(origin);
    double length = leg.getNorm();
    if (length <= SHORT_LEG_METERS) {
      return Double.POSITIVE_INFINITY;
    }
    direction = leg.div(length);
    double along = initial.dot(direction);
    if (along <= 0) {
      return Double.POSITIVE_INFINITY;
    }
    double across = initial.cross(direction);
    drift = across * across / (2 * TRACTION_SHARE * entryLimits.friction());
    goal = initial;
    restart();
    return remainingSeconds(Math.min(limits.maxSpeed(), along), length, false, speedingUp)
        + drift / (STEER_BACK_SHARE * limits.maxSpeed());
  }

  /** Moves one loop ahead. */
  void advance(double dt) {
    if (finished) {
      drive(dt);
    } else {
      change(dt);
    }
    double follow = 1 - Math.exp(-dt / delay);
    robotX += (commandX - robotX) * follow;
    robotY += (commandY - robotY) * follow;
    x += robotX * dt;
    y += robotY * dt;
  }

  /** How far off its path the robot is meant to be when the path takes over, in meters. */
  double drift() {
    return drift;
  }

  /** Whether the velocity points at the first point, so the path can take over. */
  boolean finished() {
    return finished;
  }

  /**
   * The segment's points to plan the path through from {@link #pathStart}. As many as the segment
   * has, but one the robot already passed can be further along, or where the path starts.
   */
  List<Goal> goals() {
    var points = new ArrayList<Goal>();
    for (var goal : before) {
      points.add(at(goal, pathStart));
    }
    points.addAll(goals);
    return points;
  }

  /** The heading held until the path takes over. */
  Rotation2d heading() {
    return heading;
  }

  /** Where the segment's path starts. */
  Pose2d pathStart() {
    return new Pose2d(pathStart, heading);
  }

  /** Where the robot should be now. */
  Translation2d position() {
    return new Translation2d(x, y);
  }

  /** The velocity to command now. */
  Translation2d velocity() {
    return new Translation2d(commandX, commandY);
  }
}
