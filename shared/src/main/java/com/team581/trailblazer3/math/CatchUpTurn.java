package com.team581.trailblazer3.math;

/**
 * The fastest turn that brings an angle and turn rate to zero within a rate and acceleration limit.
 * The heading reference uses it to reach a target that moved suddenly: an aim that just started, a
 * new heading at the same place, or a turn in place. Reused every loop, so it never allocates.
 */
final class CatchUpTurn {
  private double angle;
  private double rate;
  private double acceleration;

  private double direction = 1;
  private double startAngle;
  private double startRate;
  private double cruiseRate;
  private double limit = 1;
  private double rampSeconds;
  private double cruiseSeconds;
  private double totalSeconds;

  double acceleration() {
    return acceleration;
  }

  double angle() {
    return angle;
  }

  void clear() {
    start(0, 0, 1, 1);
  }

  double rate() {
    return rate;
  }

  /** Reads {@link #angle}, {@link #rate}, and {@link #acceleration} {@code seconds} from start. */
  void sample(double seconds) {
    if (seconds >= totalSeconds) {
      angle = 0;
      rate = 0;
      acceleration = 0;
      return;
    }
    double v = direction * startRate;
    double left = totalSeconds - seconds;
    double brakeSeconds = cruiseRate / limit;
    if (seconds < rampSeconds) {
      double a = Math.copySign(limit, cruiseRate - v);
      acceleration = direction * a;
      rate = direction * (v + a * seconds);
      angle = startAngle + direction * (v * seconds + a * seconds * seconds / 2);
    } else if (left > brakeSeconds) {
      acceleration = 0;
      rate = direction * cruiseRate;
      angle = -direction * (cruiseRate * (left - brakeSeconds) + cruiseRate * brakeSeconds / 2);
    } else {
      acceleration = -direction * limit;
      rate = direction * limit * left;
      angle = -direction * limit * left * left / 2;
    }
  }

  /** How long the turn takes. */
  double seconds() {
    return totalSeconds;
  }

  /** Starts {@code angle} radians from the target, turning {@code rate} rad/s relative to it. */
  void start(double angle, double rate, double maxRate, double maxAcceleration) {
    double a = Math.max(1e-3, maxAcceleration);
    double cap = Math.max(1e-2, maxRate);
    startAngle = angle;
    startRate = rate;
    limit = a;
    double distance = -angle;
    direction = distance >= rate * Math.abs(rate) / (2 * a) ? 1 : -1;
    double d = direction * distance;
    double v = direction * rate;
    double peak = Math.sqrt(Math.max(0, a * d + v * v / 2));
    cruiseRate = Math.min(peak, cap);
    // Already turning faster than the limit: the first ramp slows down to it.
    rampSeconds = Math.abs(cruiseRate - v) / a;
    double ramp = (v + cruiseRate) / 2 * rampSeconds;
    double brake = cruiseRate * cruiseRate / (2 * a);
    cruiseSeconds = cruiseRate > 1e-9 ? Math.max(0, (d - ramp - brake) / cruiseRate) : 0;
    totalSeconds = rampSeconds + cruiseSeconds + cruiseRate / a;
    sample(0);
  }
}
