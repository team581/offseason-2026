package com.team581.trailblazer3;

import com.google.common.primitives.ImmutableDoubleArray;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.SwerveModuleState;

/**
 * What the swerve wheels were measured doing at one moment. It holds copies, so it can be kept and
 * shared between threads.
 *
 * @param timestampSeconds when it was measured, on the clock given to {@link Trailblazer}
 * @param angles robot-relative wheel directions, in rad, in {@link
 *     TrailblazerConfig.Robot#modulePositionsMeters()} order: front left, front right, back left,
 *     back right
 * @param speeds wheel speeds in m/s, negative when rolling backward along the angle
 * @param vx robot-relative speed forward, in m/s
 * @param vy robot-relative speed to the left, in m/s
 * @param omega turn rate, in rad/s
 */
public record ModuleSnapshot(
    double timestampSeconds,
    ImmutableDoubleArray angles,
    ImmutableDoubleArray speeds,
    double vx,
    double vy,
    double omega) {

  /** Copies the measured wheels. A wheel that isn't moving keeps its measured direction. */
  public static ModuleSnapshot of(
      double timestampSeconds, SwerveModuleState[] modules, ChassisSpeeds robotSpeeds) {
    var angles = new double[modules.length];
    var speeds = new double[modules.length];
    for (int i = 0; i < modules.length; i++) {
      angles[i] = modules[i].angle.getRadians();
      speeds[i] = modules[i].speedMetersPerSecond;
    }
    return new ModuleSnapshot(
        timestampSeconds,
        ImmutableDoubleArray.copyOf(angles),
        ImmutableDoubleArray.copyOf(speeds),
        robotSpeeds.vxMetersPerSecond,
        robotSpeeds.vyMetersPerSecond,
        robotSpeeds.omegaRadiansPerSecond);
  }

  /** Whether every number is there and finite, for a robot with {@code modules} modules. */
  public boolean isValid(int modules) {
    return Double.isFinite(timestampSeconds)
        && Double.isFinite(vx)
        && Double.isFinite(vy)
        && Double.isFinite(omega)
        && angles.length() == modules
        && speeds.length() == modules
        && angles.stream().allMatch(Double::isFinite)
        && speeds.stream().allMatch(Double::isFinite);
  }
}
