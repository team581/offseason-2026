package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * A field pose Spot measured.
 *
 * @param timestamp Capture time in FPGA seconds.
 * @param std How wrong the position could be, in meters.
 */
public record VisionMeasurement(Pose2d pose, double timestamp, double std) {}
