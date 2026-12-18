package frc.robot.localization;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Collection;
import java.util.HashMap;
import java.util.Optional;
import java.util.TreeMap;

/**
 * How far odometry has drifted, measured by vision, and how wrong the robot pose could be.
 *
 * <p>Each frame is compared with odometry at its own capture time. The difference, its offset, is
 * how far odometry had drifted by then. Drift changes slowly, so offsets from frames captured at
 * different times, by cameras with different delays, can be combined in any order and nothing has
 * to be dropped. The drivetrain's estimator gets one measurement per loop that moves its pose to
 * odometry plus this correction.
 */
public final class VisionCorrection {
  /**
   * One camera frame.
   *
   * @param offset The frame's field position minus odometry at capture.
   * @param std How wrong the offset could be, in meters.
   */
  public record Frame(String camera, Translation2d offset, double std) {}

  /** Odometry drift per meter driven. */
  public static final double DRIFT_PER_M = .05;

  private static final double TRUSTWORTHY_M = .5;
  private static final double LOST_M = 1;
  // A loop's measurement this many deviations away from the correction is a surprise.
  private static final double SURPRISE_DEVIATIONS = 3;
  // Loops in a row of surprises before odometry is assumed to have slipped or been hit, when only
  // one camera is surprised. A single bad loop from one camera is ignored instead. Two cameras
  // surprised in the same loop are believed at once.
  private static final int SURPRISE_LOOPS = 3;
  // Sent corrections are kept longer than the estimator's 1.5 s pose history.
  private static final double HISTORY_S = 2;

  private Translation2d correction = Translation2d.kZero;
  private double deviation = Double.POSITIVE_INFINITY;
  private int surprises;
  // What the estimator was last told, by estimator timestamp.
  private final TreeMap<Double, Translation2d> sent = new TreeMap<>();

  /** How wrong the robot pose could be, in meters. */
  public double deviation() {
    return deviation;
  }

  public void drive(double distanceM) {
    deviation += distanceM * DRIFT_PER_M;
  }

  public Translation2d get() {
    return correction;
  }

  public boolean isLost() {
    return deviation >= LOST_M;
  }

  public boolean isTrustworthy() {
    return deviation <= TRUSTWORTHY_M;
  }

  /**
   * The measurement to send the estimator so its pose matches {@link #pose}, or empty if it already
   * does. Records it as sent.
   */
  public Optional<Pose2d> measurementToSend(Pose2d estimate, double timestamp) {
    var last = sent.lastEntry();
    // Without a newer odometry sample, the estimator may not have applied the last one yet.
    if (last != null && (last.getValue().equals(correction) || timestamp <= last.getKey())) {
      return Optional.empty();
    }
    var pose = pose(estimate, timestamp);
    sent.put(timestamp, correction);
    var oldest = sent.floorKey(timestamp - HISTORY_S);
    if (oldest != null) sent.headMap(oldest, false).clear();
    return Optional.of(pose);
  }

  /**
   * Odometry at {@code timestamp}, from the estimator's pose then. A correction sent at a timestamp
   * is in the estimator's poses after it.
   */
  public Pose2d odometry(Pose2d estimate, double timestamp) {
    var entry = sent.lowerEntry(timestamp);
    var then = entry == null ? Translation2d.kZero : entry.getValue();
    return new Pose2d(estimate.getTranslation().minus(then), estimate.getRotation());
  }

  /**
   * The robot pose now: odometry plus the correction.
   *
   * @param estimate The estimator's pose now.
   * @param timestamp The estimator's timestamp for {@code estimate}.
   */
  public Pose2d pose(Pose2d estimate, double timestamp) {
    var odometry = odometry(estimate, timestamp);
    return new Pose2d(odometry.getTranslation().plus(correction), odometry.getRotation());
  }

  /** Starts over after the estimator's pose was reset, which also clears its history. */
  public void reset(boolean explicitlySeeded) {
    correction = Translation2d.kZero;
    deviation = explicitlySeeded ? TRUSTWORTHY_M : Double.POSITIVE_INFINITY;
    surprises = 0;
    sent.clear();
  }

  /**
   * Fuses one loop's frames.
   *
   * <p>A camera's error is mostly a fixed offset, so its frames are averaged but count as one
   * measurement. Different cameras' offsets are independent, so they combine. The combined
   * measurement then moves the correction by {@code deviation² / (deviation² + combined²)}, and the
   * deviation becomes the smaller of the two.
   *
   * @return Whether the correction changed.
   */
  public boolean update(Collection<Frame> frames) {
    if (frames.isEmpty()) return false;
    // camera -> {Σw, Σw·x, Σw·y, smallest std}
    var cameras = new HashMap<String, double[]>();
    for (var frame : frames) {
      var sums = cameras.computeIfAbsent(frame.camera(), k -> new double[] {0, 0, 0, 1e9});
      double weight = 1 / (frame.std() * frame.std());
      sums[0] += weight;
      sums[1] += weight * frame.offset().getX();
      sums[2] += weight * frame.offset().getY();
      sums[3] = Math.min(sums[3], frame.std());
    }
    double totalWeight = 0;
    double x = 0;
    double y = 0;
    int surprisedCameras = 0;
    for (var sums : cameras.values()) {
      double weight = 1 / (sums[3] * sums[3]);
      double cameraX = sums[1] / sums[0];
      double cameraY = sums[2] / sums[0];
      totalWeight += weight;
      x += weight * cameraX;
      y += weight * cameraY;
      if (Math.hypot(cameraX - correction.getX(), cameraY - correction.getY())
          > SURPRISE_DEVIATIONS * Math.hypot(deviation, sums[3])) {
        surprisedCameras++;
      }
    }
    var measured = new Translation2d(x / totalWeight, y / totalWeight);
    double measuredDeviation = 1 / Math.sqrt(totalWeight);

    var innovation = measured.minus(correction);
    double distance = innovation.getNorm();
    if (distance > SURPRISE_DEVIATIONS * Math.hypot(deviation, measuredDeviation)) {
      if (++surprises < SURPRISE_LOOPS && surprisedCameras < 2) return false;
      // Cameras agree that odometry slipped or the robot was hit.
      deviation = Math.max(deviation, distance);
    }
    surprises = 0;

    double gain =
        Double.isInfinite(deviation)
            ? 1
            : deviation
                * deviation
                / (deviation * deviation + measuredDeviation * measuredDeviation);
    correction = correction.plus(innovation.times(gain));
    deviation = Math.min(deviation, measuredDeviation);
    return true;
  }
}
