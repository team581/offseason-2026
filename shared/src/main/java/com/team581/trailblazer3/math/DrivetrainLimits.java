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
    double lag,
    double moduleRadius,
    double inertiaShare,
    double accelerationCeiling,
    double headingP,
    double headingD) {
  /** Controller response = this many drive lags; picked when the controller was designed. */
  private static final double HEADING_RESPONSE_MULTIPLIER = 3;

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
        Math.min(
            0.5
                * steerEffectiveVoltage
                * robot.steerMotor().KvRadPerSecPerVolt
                / robot.steerGearRatio(),
            0.50 / (lag + nominalDt / 2)),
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

  /** Heading P: the carpet gain, capped so the robot can respond within three drive lags. */
  public static double headingGain(double headingP, double lagSeconds, double periodSeconds) {
    return Math.min(
        headingP,
        1 / (HEADING_RESPONSE_MULTIPLIER * responseDelaySeconds(lagSeconds, periodSeconds)));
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
        lag,
        moduleRadius,
        inertiaShare,
        Math.min(accelerationCeiling, caps.maxAcceleration()),
        headingP,
        headingD);
  }

  public double acceleration(double speed) {
    return Math.min(accelerationCeiling, motorAcceleration(robot, freeSpeed, speed));
  }

  public double availableTraction(double omega, double alpha) {
    return Math.max(
        0, friction - moduleRadius * Math.hypot(inertiaShare * alpha, 0.12 * omega * omega));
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
