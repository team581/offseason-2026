package frc.robot.localization;

import frc.robot.swerve.Swerve;

/**
 * How wrong the robot pose could be, in meters. The same kind of number as a vision measurement's
 * deviation, so the two can be compared directly.
 */
public final class TrustFactor {
  private static final double TRUSTWORTHY_M = .5;
  private static final double LOST_M = 1;
  // Odometry drift per meter driven.
  private static final double DRIFT_PER_M = .05;

  private double deviation = Double.POSITIVE_INFINITY;

  public void drive(double distanceM) {
    deviation += distanceM * DRIFT_PER_M;
  }

  /**
   * Takes in a measurement that is about to be sent to the estimator.
   *
   * @param measurementDeviation How wrong the measurement could be, in meters.
   * @param distanceSinceCaptureM How far the robot has driven since the measurement was captured.
   * @return The std dev to send with it, which makes the estimator move the pose toward the
   *     measurement by {@code deviation² / (deviation² + measurementDeviation²)}.
   */
  public double fuse(double measurementDeviation, double distanceSinceCaptureM) {
    // The estimator moves the pose by TRANSLATION_STD_DEV / (TRANSLATION_STD_DEV + std).
    double std =
        Swerve.TRANSLATION_STD_DEV
            * (measurementDeviation * measurementDeviation)
            / (deviation * deviation);
    // A camera's error is mostly a fixed offset, so more measurements don't average it away: the
    // pose is only as good as the best one. The measurement describes the pose at capture, so the
    // odometry drift since then still applies to the pose now.
    deviation = Math.min(deviation, measurementDeviation + distanceSinceCaptureM * DRIFT_PER_M);
    return std;
  }

  public double get() {
    return deviation;
  }

  public boolean isLost() {
    return deviation >= LOST_M;
  }

  public boolean isTrustworthy() {
    return deviation <= TRUSTWORTHY_M;
  }

  public void reset(boolean explicitlySeeded) {
    deviation = explicitlySeeded ? TRUSTWORTHY_M : Double.POSITIVE_INFINITY;
  }
}
