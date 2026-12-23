package com.team581.trailblazer3.math;

import edu.wpi.first.math.MathUtil;

/**
 * Turns the robot. Every heading goes through this one law: headings spread over a path, an aim the
 * robot code sets, and turns in place.
 *
 * <p>The reference is the target plus a {@link CatchUpTurn}. While the target moves smoothly the
 * catch-up is empty and the robot tracks the target itself. When the target jumps, the catch-up
 * brings the reference to it as fast as the turn limits allow. The command is where the reference
 * will be once the drive responds, plus feedback on the measured heading and yaw rate, braked so
 * the robot doesn't overshoot where the turn ends.
 */
final class HeadingController {
  /** A target that moves further than this in one loop jumped; less is measurement noise. */
  private static final double JUMP_RADIANS = 0.20;

  /** Feedback alone brings a robot back from less than this. */
  private static final double KNOCKED_OFF_RADIANS = Math.toRadians(20);

  /** A robot this close to its target, and turning this close to its rate, just tracks it. */
  private static final double ON_TARGET_RADIANS = Math.toRadians(3.5);

  private static final double ON_TARGET_RATE = 0.5;

  /** How long an aim is expected to keep moving at the rate it moves now. */
  private static final double AIM_HORIZON_SECONDS = 0.5;

  /** How far ahead a turn is commanded so the robot turns with the reference, in seconds. */
  static double lead(DrivetrainLimits limits, double dt) {
    return 2 * limits.lag() + dt / 2;
  }

  private final CatchUpTurn catchUp = new CatchUpTurn();
  private boolean started;
  private double targetAngle;
  private double targetRate;
  private double angle;
  private double rate;
  private double acceleration;
  private double aheadAngle;

  private double aheadRate;

  private double aheadAcceleration;

  double acceleration() {
    return acceleration;
  }

  /**
   * Moves the reference one loop toward a target at {@code nextAngle}, turning at {@code nextRate}
   * and {@code nextAcceleration}. The catch-up turn keeps within {@code maxRate} and {@code
   * maxAcceleration}.
   */
  void advance(
      double nextAngle,
      double nextRate,
      double nextAcceleration,
      double maxRate,
      double maxAcceleration,
      double dt) {
    double offset;
    double offsetRate;
    if (!started) {
      offset = angle - nextAngle;
      offsetRate = rate - nextRate;
      if (Math.abs(offset) <= ON_TARGET_RADIANS && Math.abs(offsetRate) <= ON_TARGET_RATE) {
        offset = 0;
        offsetRate = 0;
      }
    } else {
      double jump = nextAngle - (targetAngle + targetRate * dt);
      boolean jumped = Math.abs(jump) > JUMP_RADIANS;
      catchUp.sample(dt);
      offset = catchUp.angle() - (jumped ? jump : 0);
      offsetRate = catchUp.rate() + (jumped ? targetRate - nextRate : 0);
    }
    started = true;
    targetAngle = nextAngle;
    targetRate = nextRate;
    if (offset == 0 && offsetRate == 0) {
      catchUp.clear();
    } else {
      // Turning the way the target already moves leaves less turn rate to catch up with.
      double room = maxRate - Math.copySign(nextRate, -offset) * Math.signum(nextRate);
      catchUp.start(offset, offsetRate, Math.max(0.10 * maxRate, room), maxAcceleration);
    }
    angle = nextAngle + catchUp.angle();
    rate = nextRate + catchUp.rate();
    acceleration = nextAcceleration + catchUp.acceleration();
  }

  double aheadAcceleration() {
    return aheadAcceleration;
  }

  double aheadAngle() {
    return aheadAngle;
  }

  double aheadRate() {
    return aheadRate;
  }

  double angle() {
    return angle;
  }

  /** Whether the reference is still turning to reach its target. */
  boolean catchingUp() {
    return Math.abs(catchUp.angle()) > ON_TARGET_RADIANS;
  }

  /**
   * The turn rate to command.
   *
   * @param futureTargetRate the target's turn rate once the drive responds, in {@link #lead}
   * @param restAngle where this turn next comes to rest
   * @param restRate how fast the robot may still turn there
   */
  double command(
      double measuredAngle,
      double measuredRate,
      double previousCommand,
      double futureTargetRate,
      double restAngle,
      double restRate,
      DrivetrainLimits limits,
      double dt) {
    double measured = unwrap(measuredAngle);
    catchUp.sample(lead(limits, dt));
    double ahead = futureTargetRate + catchUp.rate();
    catchUp.sample(0);
    double demand =
        ahead + limits.headingP() * (angle - measured) + limits.headingD() * (rate - measuredRate);
    double direction = Math.signum(restAngle - measured);
    if (demand * direction > 0) {
      // Budget both the lag distance and the angle swept braking from demand to the rest rate.
      double brakingLead = limits.maxAlpha() * 2 * limits.lag();
      double base = Math.abs(restRate) + brakingLead;
      double remaining = Math.max(0, direction * (restAngle - measured));
      double cap = Math.sqrt(base * base + 2 * limits.maxAlpha() * remaining) - brakingLead;
      demand = direction * Math.min(Math.abs(demand), cap);
    }
    double step = limits.maxAlpha() * dt;
    return MathUtil.clamp(
        MathUtil.clamp(demand, -limits.maxOmega(), limits.maxOmega()),
        previousCommand - step,
        previousCommand + step);
  }

  /** Puts the reference on the robot, for a turn that is finished and only holds. */
  void hold(double measuredAngle) {
    angle = measuredAngle;
    rate = 0;
    acceleration = 0;
  }

  /** Whether the robot is so far from the reference that something pushed it off. */
  boolean knockedOff(double measuredAngle) {
    return started && Math.abs(unwrap(measuredAngle) - angle) > KNOCKED_OFF_RADIANS;
  }

  void reset() {
    started = false;
    catchUp.clear();
  }

  /**
   * Reads the turn under way {@code seconds} from now into {@link #aheadAngle}, {@link #aheadRate},
   * and {@link #aheadAcceleration}, relative to where the target is now. With {@code aiming} the
   * target's own turn rate counts too; otherwise the path's headings already account for it.
   */
  void sampleAhead(double seconds, boolean aiming) {
    catchUp.sample(seconds);
    aheadAngle = catchUp.angle();
    aheadRate = catchUp.rate();
    aheadAcceleration = catchUp.acceleration();
    catchUp.sample(0);
    if (aiming) {
      aheadAngle += targetRate * Math.min(seconds, AIM_HORIZON_SECONDS);
      aheadRate += seconds < AIM_HORIZON_SECONDS ? targetRate : 0;
    }
  }

  boolean started() {
    return started;
  }

  /**
   * Starts the reference at the robot instead of the target, for a new target or after the loop
   * stalled. {@code measuredAngle} must be on the target's turn, see {@link #unwrap}.
   */
  void startFrom(double measuredAngle, double measuredRate) {
    started = false;
    angle = measuredAngle;
    rate = measuredRate;
  }

  double targetAngle() {
    return targetAngle;
  }

  double targetRate() {
    return targetRate;
  }

  /** Whether the reference is turning, instead of holding a heading. */
  boolean turning() {
    return Math.abs(rate) > 1e-3 || Math.abs(acceleration) > 1e-3;
  }

  /** {@code measuredAngle} plus whole turns, on the same turn as the reference. */
  double unwrap(double measuredAngle) {
    return started ? angle + MathUtil.angleModulus(measuredAngle - angle) : measuredAngle;
  }
}
