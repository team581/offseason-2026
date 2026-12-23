package com.team581.trailblazer3.math;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.MathUtil;

/**
 * Limits calculated from a {@link TrailblazerConfig}, capped by a segment's limits. Nothing here is
 * tuned by hand; the fixed factors (0.91, 0.85, 0.90, 0.50, ...) are safety margins of the model.
 *
 * @param robot the robot facts these were calculated from
 * @param maxSpeed top chassis speed, in m/s ({@code min(maxWheelSpeed, segment cap)})
 * @param maxWheelSpeed usable wheel speed, in m/s ({@code 0.91 * freeSpeed})
 * @param freeSpeed unloaded wheel speed at nominal voltage, in m/s
 * @param braking hardest braking, in m/s² ({@code min(carpet braking, segment cap)})
 * @param friction acceleration before the wheels slip, in m/s²
 * @param lateral cornering acceleration, in m/s² ({@code 0.85 * friction})
 * @param maxOmega top turn rate, in rad/s
 * @param maxAlpha top turn acceleration, in rad/s²
 * @param turnRate fastest the path direction can change, in rad/s
 * @param steerRate fastest a module can steer, in rad/s (half the steer motor's free speed)
 * @param lag drive response time, in s
 * @param moduleRadius farthest module from robot center, in m
 * @param inertiaShare how much traction turning acceleration uses, 0 to 1
 * @param accelerationCeiling segment acceleration cap, in m/s² (infinite when uncapped)
 * @param headingP heading error gain, in 1/s
 * @param headingD heading rate damping
 */
public record DrivetrainLimits(
    TrailblazerConfig.Robot robot,
    double maxSpeed,
    double maxWheelSpeed,
    double freeSpeed,
    double braking,
    double friction,
    double lateral,
    double maxOmega,
    double maxAlpha,
    double turnRate,
    double steerRate,
    double lag,
    double moduleRadius,
    double inertiaShare,
    double accelerationCeiling,
    double headingP,
    double headingD) {
  /** Controller response = this many drive lags; picked when the controller was designed. */
  private static final double TRANSLATION_RESPONSE_MULTIPLIER = 4;

  private static final double MIN_TRANSLATION_RESPONSE_SECONDS = 0.12;

  /** Calculates the robot's limits, then applies a segment's caps. */
  public static DrivetrainLimits derive(
      TrailblazerConfig config, double nominalDt, AutoSegment.Limits caps) {
    return derive(config, nominalDt).withCaps(caps);
  }

  /** Calculates the robot's limits with no segment caps. */
  public static DrivetrainLimits derive(TrailblazerConfig config, double nominalDt) {
    var robot = config.robot();
    var carpet = config.carpet();
    var modulePositions = robot.modulePositionsMeters();
    double radius = 0.0;
    double squaredRadii = 0.0;
    for (int i = 0; i < modulePositions.size(); i++) {
      var position = modulePositions.get(i);
      double normSq = position.dot(position);
      squaredRadii += normSq;
      radius = Math.max(radius, Math.sqrt(normSq));
    }
    double voltage = robot.driveMotor().nominalVoltageVolts;
    double free =
        (voltage - robot.staticFrictionVolts())
            * robot.driveMotor().KvRadPerSecPerVolt
            * robot.wheelRadiusMeters()
            / robot.driveGearRatio();
    double wheelSpeed = 0.91 * free;
    double friction = carpet.frictionLimit();
    double lag = carpet.driveResponseLagSeconds();
    double raw = motorAcceleration(robot, free, 0) / 0.90;
    double steerEffectiveVoltage =
        Math.max(
            0,
            robot.steerMotor().nominalVoltageVolts
                - Math.min(
                    robot.staticFrictionVolts(), 0.5 * robot.steerMotor().nominalVoltageVolts));
    double steerRate =
        0.5
            * steerEffectiveVoltage
            * robot.steerMotor().KvRadPerSecPerVolt
            / robot.steerGearRatio();
    return new DrivetrainLimits(
        robot,
        wheelSpeed,
        wheelSpeed,
        free,
        carpet.maxBrakingDeceleration(),
        friction,
        0.85 * friction,
        0.85 * wheelSpeed / radius,
        0.85 * robot.massKg() * Math.min(raw, friction) * radius / robot.yawMoiKgMetersSq(),
        Math.min(steerRate, 0.50 / (lag + nominalDt / 2)),
        steerRate,
        lag,
        radius,
        Math.min(1, 4 * robot.yawMoiKgMetersSq() / (robot.massKg() * squaredRadii)),
        Double.POSITIVE_INFINITY,
        carpet.headingP(),
        carpet.headingD());
  }

  /**
   * Seconds from a command to the drive following it: the response lag plus half a loop, since each
   * command is held for one loop.
   */
  public static double responseDelaySeconds(double lagSeconds, double periodSeconds) {
    return lagSeconds + periodSeconds / 2;
  }

  /** Translation response time in seconds; its inverse is the position error gain. */
  public static double translationResponseSeconds(double lagSeconds, double periodSeconds) {
    return Math.max(
        MIN_TRANSLATION_RESPONSE_SECONDS,
        TRANSLATION_RESPONSE_MULTIPLIER * responseDelaySeconds(lagSeconds, periodSeconds));
  }

  /**
   * Acceleration in m/s² the drive motors give at {@code speed}: current (limited by back EMF, slip
   * current, battery and inverter losses) → torque → wheel force → force / mass.
   */
  static double motorAcceleration(TrailblazerConfig.Robot robot, double freeSpeed, double speed) {
    var motor = robot.driveMotor();
    double voltage = motor.nominalVoltageVolts;
    double emf =
        robot.staticFrictionVolts() + (voltage - robot.staticFrictionVolts()) * speed / freeSpeed;
    double resistance = motor.rOhms;
    double batteryResistance = 0.018;
    double inverterEfficiency = 0.95;
    double current =
        Math.min(
            robot.slipCurrentAmps(),
            Math.max(0, voltage - emf) / (resistance + 4 * batteryResistance / inverterEfficiency));
    return 0.90
        * 4
        * 0.90
        * robot.driveGearRatio()
        * motor.KtNMPerAmp
        * Math.max(0, current - motor.freeCurrentAmps)
        / (robot.massKg() * robot.wheelRadiusMeters());
  }

  /** Applies a segment's caps; infinite caps leave the robot's limits as they are. */
  public DrivetrainLimits withCaps(AutoSegment.Limits caps) {
    return new DrivetrainLimits(
        robot,
        Math.min(maxSpeed, caps.maxSpeed()),
        maxWheelSpeed,
        freeSpeed,
        Math.min(braking, caps.maxBraking()),
        friction,
        lateral,
        Math.min(maxOmega, caps.maxAngularSpeed()),
        Math.min(maxAlpha, caps.maxAngularAcceleration()),
        turnRate,
        steerRate,
        lag,
        moduleRadius,
        inertiaShare,
        Math.min(accelerationCeiling, caps.maxAcceleration()),
        headingP,
        headingD);
  }

  /**
   * These limits for changing direction instead of stopping somewhere: the robot may slow down with
   * all of its traction, up to {@code maxBraking}. {@link #braking} is lower so a stop lands where
   * it should, but turning a velocity around is one push the whole way, and slowing down with it
   * slips no sooner than speeding up. A robot already going {@code speed} may be over the top speed
   * and has to be able to slow down while it turns.
   */
  DrivetrainLimits forTurningAround(double maxBraking, double speed) {
    return new DrivetrainLimits(
        robot,
        Math.max(maxSpeed, speed),
        Math.max(maxWheelSpeed, speed),
        freeSpeed,
        Math.min(friction, maxBraking),
        friction,
        lateral,
        maxOmega,
        maxAlpha,
        turnRate,
        steerRate,
        lag,
        moduleRadius,
        inertiaShare,
        accelerationCeiling,
        headingP,
        headingD);
  }

  public double acceleration(double speed) {
    return Math.min(accelerationCeiling, motorAcceleration(robot, freeSpeed, speed));
  }

  /*
   * Per-module limits. Units are acceleration (a module's force divided by m/4), so friction is
   * used as configured. Module i sits at field-frame lever e = perp(R(heading)·r); its wheel moves
   * at v + ω·e and is pushed with a + inertiaShare·α·e, the force InterpolatedTrajectoryRequest
   * sends it. The limits are: speed |v + ω·e| <= maxWheelSpeed, traction |a + c·α·e| <= friction,
   * motor (force along the wheel) <= moduleMotor(wheel speed), and steering (the wheel's direction
   * changes at most steerRate).
   */

  public int moduleCount() {
    return robot.modulePositionsMeters().size();
  }

  /** Field-frame lever x of module {@code i} at a heading with this cosine and sine. */
  public double leverX(int i, double cos, double sin) {
    var r = robot.modulePositionsMeters().get(i);
    return -(r.getX() * sin + r.getY() * cos);
  }

  /** Field-frame lever y of module {@code i} at a heading with this cosine and sine. */
  public double leverY(int i, double cos, double sin) {
    var r = robot.modulePositionsMeters().get(i);
    return r.getX() * cos - r.getY() * sin;
  }

  /** Force along the wheel one module's motor gives at {@code wheelSpeed}, as acceleration. */
  public double moduleMotor(double wheelSpeed) {
    return motorAcceleration(robot, freeSpeed, Math.abs(wheelSpeed));
  }

  /**
   * The acceleration along the direction {@code (dx, dy)}, forward or backward, that every module
   * has traction for while turning at {@code alpha}. Writes {@code scratch}.
   */
  public double tractionAlong(
      double dx, double dy, double alpha, double cos, double sin, double[] scratch) {
    scratch[0] = -friction;
    scratch[1] = friction;
    double share = inertiaShare * alpha;
    for (int i = 0; i < moduleCount(); i++) {
      within(dx, dy, share * leverX(i, cos, sin), share * leverY(i, cos, sin), friction, scratch);
    }
    return Math.max(0, Math.min(-scratch[0], scratch[1]));
  }

  /** Below this wheel speed a module does not steer. */
  public static final double STEER_DEADBAND = 0.05;

  /**
   * Steering for one loop: a wheel now moving at {@code wheelX} (field frame) on a robot turning at
   * {@code omega} may point its next velocity w at most steerRate·dt from where it points now, or
   * slow down through the deadband to reverse. That is {@code n·w <= 0} for the two normals written
   * to {@code out} as {@code [n1x, n1y, n2x, n2y]}. Returns false when the wheel is too slow to
   * steer.
   */
  public boolean steerCone(double wheelX, double wheelY, double omega, double dt, double[] out) {
    double speed = Math.hypot(wheelX, wheelY);
    if (speed < STEER_DEADBAND) {
      return false;
    }
    double turned = omega * dt;
    double dx = (wheelX * Math.cos(turned) - wheelY * Math.sin(turned)) / speed;
    double dy = (wheelX * Math.sin(turned) + wheelY * Math.cos(turned)) / speed;
    double tan = Math.tan(Math.min(steerRate * dt, 1.4));
    out[0] = dy - tan * dx;
    out[1] = -dx - tan * dy;
    out[2] = -dy - tan * dx;
    out[3] = dx - tan * dy;
    return true;
  }

  /**
   * Narrows {@code range = [low, high]} to the t with {@code |P·t + Q| <= r} for vectors P, Q. A
   * module's speed, traction, and turn limits all take this form in the quantity being solved for.
   * An empty result has {@code low > high}.
   */
  public static void within(double px, double py, double qx, double qy, double r, double[] range) {
    double pp = px * px + py * py;
    double pq = px * qx + py * qy;
    double qq = qx * qx + qy * qy - r * r;
    if (pp < 1e-12) {
      if (qq > 1e-12) {
        range[0] = Double.POSITIVE_INFINITY;
        range[1] = Double.NEGATIVE_INFINITY;
      }
      return;
    }
    double discriminant = pq * pq - pp * qq;
    if (discriminant < 0) {
      range[0] = Double.POSITIVE_INFINITY;
      range[1] = Double.NEGATIVE_INFINITY;
      return;
    }
    double root = Math.sqrt(discriminant);
    range[0] = Math.max(range[0], (-pq - root) / pp);
    range[1] = Math.min(range[1], (-pq + root) / pp);
  }

  /** Narrows {@code range} to the t with {@code p·t + q <= limit}. */
  public static void below(double p, double q, double limit, double[] range) {
    if (Math.abs(p) < 1e-12) {
      if (q > limit + 1e-12) {
        range[0] = Double.POSITIVE_INFINITY;
        range[1] = Double.NEGATIVE_INFINITY;
      }
    } else if (p > 0) {
      range[1] = Math.min(range[1], (limit - q) / p);
    } else {
      range[0] = Math.max(range[0], (limit - q) / p);
    }
  }

  public double rotationSpeed(double velocity) {
    double share = MathUtil.clamp(1 - velocity / 0.50, 0, 1);
    return Math.min(
        maxOmega,
        Math.min(
            (0.45 + 0.55 * share) * maxWheelSpeed / moduleRadius,
            Math.sqrt(0.8 * (0.40 + 0.60 * share) * friction / (0.12 * moduleRadius))));
  }

  public double rotationAccel(double velocity) {
    double share = MathUtil.clamp(1 - velocity / 0.50, 0, 1);
    return Math.min(maxAlpha, (0.40 + 0.60 * share) * friction / (inertiaShare * moduleRadius));
  }
}
