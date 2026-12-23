package frc.robot.vision;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * A field pose Spot measured.
 *
 * @param camera The camera that captured it.
 * @param offset The measured position minus odometry at capture.
 * @param timestamp Capture time in FPGA seconds.
 * @param std How wrong the position could be, in meters.
 */
public record VisionMeasurement(
    String camera, Pose2d pose, Translation2d offset, double timestamp, double std) {}
