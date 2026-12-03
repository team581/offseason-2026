package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;

import com.google.common.collect.ImmutableList;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import java.util.List;

/**
 * Every number Trailblazer needs about a robot. Nothing else is tuned by hand: speed, acceleration,
 * and turning limits are calculated from these in {@code DrivetrainLimits}.
 *
 * @param robot facts about the robot
 * @param carpet what the robot does on carpet
 */
public record TrailblazerConfig(Robot robot, Carpet carpet) {
  /**
   * Facts about the robot. Change them when the robot changes.
   *
   * @param massKg whole robot with battery and bumpers
   * @param yawMoiKgMetersSq turning inertia, from CAD
   * @param wheelRadiusMeters measured wheel radius
   * @param driveGearRatio drive motor turns per wheel turn
   * @param steerGearRatio steer motor turns per module turn
   * @param modulePositionsMeters module centers from robot center, from CAD
   * @param driveMotor drive motor model
   * @param steerMotor steer motor model
   * @param slipCurrentAmps drive current where the wheels start slipping
   * @param staticFrictionVolts voltage that just starts the wheels moving
   */
  public record Robot(
      double massKg,
      double yawMoiKgMetersSq,
      double wheelRadiusMeters,
      double driveGearRatio,
      double steerGearRatio,
      List<Translation2d> modulePositionsMeters,
      DCMotor driveMotor,
      DCMotor steerMotor,
      double slipCurrentAmps,
      double staticFrictionVolts) {
    public Robot {
      modulePositionsMeters = List.copyOf(modulePositionsMeters);
      checkArgument(
          massKg >= 20
              && massKg <= 80
              && yawMoiKgMetersSq > 0
              && wheelRadiusMeters >= 0.035
              && wheelRadiusMeters <= 0.080
              && driveGearRatio > 0
              && steerGearRatio > 0
              && slipCurrentAmps > 0
              && staticFrictionVolts >= 0
              && staticFrictionVolts < driveMotor.nominalVoltageVolts
              && modulePositionsMeters.size() == 4,
          "Robot numbers are outside what a swerve robot can have");
    }
  }

  /**
   * What the robot does on carpet. Measure or tune them by driving the robot.
   *
   * @param frictionLimit fastest the robot speeds up before the wheels slip, in m/s²
   * @param maxBrakingDeceleration fastest the robot slows down, in m/s²
   * @param driveResponseLagSeconds how long the drive takes to respond to a new speed
   * @param headingP turn speed per radian of heading error, in 1/s
   * @param headingD how much the heading controller damps turning
   */
  public record Carpet(
      double frictionLimit,
      double maxBrakingDeceleration,
      double driveResponseLagSeconds,
      double headingP,
      double headingD) {
    public Carpet {
      checkArgument(
          frictionLimit > 0
              && maxBrakingDeceleration > 0
              && driveResponseLagSeconds >= 0.010
              && driveResponseLagSeconds <= 0.10
              && headingP >= 0
              && headingD >= 0,
          "Carpet numbers are outside what a robot can do");
    }
  }

  /** Comp bot (581). */
  public static final TrailblazerConfig COMP_BOT =
      new TrailblazerConfig(
          new Robot(
              61.2,
              5.20,
              Units.inchesToMeters(2.0),
              7.673684210526316,
              12.1,
              modules(11.0, 11.75),
              DCMotor.getKrakenX60Foc(1),
              DCMotor.getKrakenX44Foc(1),
              120.0,
              0.20),
          new Carpet(8.5, 6.0, 0.055, 8, 0.4));

  /** Offseason bot (9991). */
  public static final TrailblazerConfig OFFSEASON_BOT =
      new TrailblazerConfig(
          new Robot(
              59.0,
              4.95,
              Units.inchesToMeters(2.0),
              7.846153846153847,
              11.314285714285717,
              modules(10.0, 12.0),
              DCMotor.getKrakenX60Foc(1),
              DCMotor.getKrakenX44Foc(1),
              120.0,
              0.20),
          new Carpet(8.5, 6.0, 0.055, 8, 0.4));

  /** New member bot (9981). */
  public static final TrailblazerConfig NEW_MEMBER_BOT =
      new TrailblazerConfig(
          new Robot(
              56.0,
              4.80,
              Units.inchesToMeters(2.0),
              7.673684210526316,
              12.1,
              modules(11.0, 11.75),
              DCMotor.getKrakenX60(1),
              DCMotor.getKrakenX44(1),
              90.0,
              0.20),
          new Carpet(8.0, 5.5, 0.060, 8, 0.4));

  /** Front left, front right, back left, back right, from inches forward and left of center. */
  private static List<Translation2d> modules(double xInches, double yInches) {
    double x = Units.inchesToMeters(xInches);
    double y = Units.inchesToMeters(yInches);
    return ImmutableList.of(
        new Translation2d(x, y),
        new Translation2d(x, -y),
        new Translation2d(-x, y),
        new Translation2d(-x, -y));
  }
}
