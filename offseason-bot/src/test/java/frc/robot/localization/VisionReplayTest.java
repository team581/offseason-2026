package frc.robot.localization;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.SerializationFeature;
import com.team581.spot.Spot;
import com.team581.spot.SpotCameraStatus;
import com.team581.spot.SpotEstimate;
import com.team581.spot.SpotStatus;
import com.team581.util.AprilTags;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.estimator.PoseEstimator;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Twist2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.kinematics.Kinematics;
import edu.wpi.first.math.kinematics.Odometry;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.networktables.StructPublisher;
import frc.robot.swerve.Swerve;
import frc.robot.vision.Vision;
import frc.robot.vision.VisionMeasurement;
import java.io.IOException;
import java.io.PrintWriter;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Optional;
import java.util.function.DoubleFunction;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/**
 * Replays scenarios from tools/vision_replay/prepare.py through the real Vision class and both ways
 * of fusing it: today's (every frame to the estimator) and VisionCorrection (one measurement per
 * loop). WPILib's PoseEstimator stands in for CTRE's, which is based on it.
 *
 * <p>Run with {@code VISION_REPLAY_DIR=<scenarios> ./gradlew :offseason-bot:test --tests
 * '*VisionReplayTest'}. Skipped otherwise.
 */
@EnabledIfEnvironmentVariable(named = "VISION_REPLAY_DIR", matches = ".+")
final class VisionReplayTest {
  record Frame(
      String camera,
      double arrival,
      double capture,
      Pose3d pose,
      int[] tags,
      double distance,
      double area,
      double error) {}

  enum Method {
    TODAY,
    CORRECTION
  }

  static final class PoseKinematics implements Kinematics<ChassisSpeeds, Wheels> {
    @Override
    public Wheels copy(Wheels positions) {
      return new Wheels(positions.x, positions.y, positions.theta);
    }

    @Override
    public void copyInto(Wheels positions, Wheels output) {
      output.x = positions.x;
      output.y = positions.y;
      output.theta = positions.theta;
    }

    @Override
    public Wheels interpolate(Wheels start, Wheels end, double t) {
      return new Wheels(
          start.x + (end.x - start.x) * t,
          start.y + (end.y - start.y) * t,
          start.theta + (end.theta - start.theta) * t);
    }

    @Override
    public ChassisSpeeds toChassisSpeeds(ChassisSpeeds speeds) {
      return speeds;
    }

    @Override
    public Twist2d toTwist2d(Wheels start, Wheels end) {
      return start.pose().log(end.pose());
    }

    @Override
    public ChassisSpeeds toWheelSpeeds(ChassisSpeeds speeds) {
      return speeds;
    }
  }

  record Scenario(
      String name,
      double[][] truth,
      double[][] odometry,
      List<Frame> frames,
      List<double[]> hits,
      List<String> cameras,
      Map<String, Object> meta) {}

  /** Today's TrustFactor, copied from before VisionCorrection. */
  static final class TodayTrustFactor {
    private static final double DRIFT_PER_M = .05;
    private double deviation = Double.POSITIVE_INFINITY;

    void drive(double distanceM) {
      deviation += distanceM * DRIFT_PER_M;
    }

    double fuse(double measurementDeviation, double distanceSinceCaptureM) {
      double std =
          Swerve.TRANSLATION_STD_DEV
              * (measurementDeviation * measurementDeviation)
              / (deviation * deviation);
      deviation = Math.min(deviation, measurementDeviation + distanceSinceCaptureM * DRIFT_PER_M);
      return std;
    }

    double get() {
      return deviation;
    }

    void reset(boolean explicitlySeeded) {
      deviation = explicitlySeeded ? .5 : Double.POSITIVE_INFINITY;
    }
  }

  /** Odometry pose as "wheel positions", so the estimator reproduces logged odometry exactly. */
  static final class Wheels {
    double x;
    double y;
    double theta;

    Wheels(double x, double y, double theta) {
      this.x = x;
      this.y = y;
      this.theta = theta;
    }

    Pose2d pose() {
      return new Pose2d(x, y, Rotation2d.fromRadians(theta));
    }
  }

  private static final double LOOP_S = .02;

  private static final double WARMUP_S = 2;

  private static final double STILL_MPS = .1;

  @SuppressWarnings("unchecked")
  private static Scenario load(Path dir) throws IOException {
    var frames = new ArrayList<Frame>();
    for (var line : Files.readAllLines(dir.resolve("frames.csv"))) {
      var c = line.split(",", -1);
      var tags =
          c[9].isBlank()
              ? new int[0]
              : Arrays.stream(c[9].trim().split(" ")).mapToInt(Integer::parseInt).toArray();
      frames.add(
          new Frame(
              c[0],
              Double.parseDouble(c[1]),
              Double.parseDouble(c[2]),
              new Pose3d(
                  Double.parseDouble(c[3]),
                  Double.parseDouble(c[4]),
                  Double.parseDouble(c[5]),
                  new Rotation3d(
                      Double.parseDouble(c[6]),
                      Double.parseDouble(c[7]),
                      Double.parseDouble(c[8]))),
              tags,
              Double.parseDouble(c[10]),
              Double.parseDouble(c[11]),
              Double.parseDouble(c[12])));
    }
    var meta = new ObjectMapper().readValue(dir.resolve("meta.json").toFile(), LinkedHashMap.class);
    return new Scenario(
        dir.getFileName().toString(),
        readTable(dir.resolve("truth.csv")),
        readTable(dir.resolve("odometry.csv")),
        frames,
        List.of(readTable(dir.resolve("hits.csv"))),
        (List<String>) meta.get("cameras"),
        meta);
  }

  private static double mean(List<Double> values) {
    return values.stream().mapToDouble(Double::doubleValue).average().orElse(Double.NaN);
  }

  private static double percentile(List<Double> values, double p) {
    if (values.isEmpty()) return Double.NaN;
    var sorted = values.stream().mapToDouble(Double::doubleValue).sorted().toArray();
    return sorted[(int) Math.min(sorted.length - 1, Math.floor(p * sorted.length))];
  }

  private static double[][] readTable(Path path) throws IOException {
    return Files.readAllLines(path).stream()
        .filter(line -> !line.isBlank())
        .map(line -> Arrays.stream(line.split(",")).mapToDouble(Double::parseDouble).toArray())
        .toArray(double[][]::new);
  }

  private static Map<String, Object> run(Scenario s, Method method, Path dir) throws IOException {
    var nt = NetworkTableInstance.create();
    var statusPublisher = nt.getStructTopic("/Spot/outputs/status", SpotStatus.struct).publish();
    statusPublisher.set(new SpotStatus("replay", SpotStatus.State.READY, false));
    var publishers = new HashMap<String, StructPublisher<SpotEstimate>>();
    var cameraStatus = new ArrayList<StructPublisher<SpotCameraStatus>>();
    for (var name : s.cameras()) {
      var prefix = "/Spot/outputs/cameras/" + name + "/";
      publishers.put(
          name,
          nt.getStructTopic(prefix + "estimate", SpotEstimate.struct)
              .publish(PubSubOption.keepDuplicates(true), PubSubOption.sendAll(true)));
      var status = nt.getStructTopic(prefix + "status", SpotCameraStatus.struct).publish();
      status.set(new SpotCameraStatus(SpotCameraStatus.State.STREAMING, 100, 0));
      cameraStatus.add(status);
    }

    var truth = s.truth();
    var odometry = s.odometry();
    var kinematics = new PoseKinematics();
    var start = new Wheels(odometry[0][1], odometry[0][2], odometry[0][3]);
    var estimator =
        new PoseEstimator<>(
            kinematics,
            new Odometry<>(kinematics, start.pose().getRotation(), start, start.pose()),
            VecBuilder.fill(Swerve.TRANSLATION_STD_DEV, Swerve.TRANSLATION_STD_DEV, .002),
            VecBuilder.fill(.9, .9, .9));

    var today = new TodayTrustFactor();
    today.reset(true);
    var correction = new VisionCorrection();
    correction.reset(true);

    double[] clock = {truth[0][0]};
    double[] motion = {0, 0};
    DoubleFunction<Optional<Pose2d>> poseAt =
        method == Method.TODAY
            ? estimator::sampleAt
            : t -> estimator.sampleAt(t).map(p -> correction.odometry(p, t));
    var vision =
        new Vision(
            new Spot(nt, "", AprilTags.FIELD_LAYOUT),
            s.cameras(),
            poseAt,
            () -> new Vision.Motion(motion[0], motion[1], 0),
            () -> clock[0],
            () -> true);

    int odometryIndex = 0;
    int frameIndex = 0;
    double lastOdometryTime = odometry[0][0];
    double lastMeasurementTimestamp = Double.NEGATIVE_INFINITY;
    long accepted = 0;
    long fused = 0;
    long dropped = 0;
    long estimatorCalls = 0;
    var errors = new ArrayList<Double>();
    var jitters = new ArrayList<Double>();
    var stillJitters = new ArrayList<Double>();
    var computeMicros = new ArrayList<Double>();
    var trustCovers = new ArrayList<Double>();
    long trustworthyLoops = 0;
    long falselyTrustworthy = 0;
    long loops = 0;
    double maxEstimatorMismatch = 0;
    Pose2d previousPose = null;
    double[] previousTruth = null;
    var loopRows = new ArrayList<double[]>();
    var hitErrors = new HashMap<Double, List<Double>>();
    double[] hitOffsets = {.1, .25, .5, 1., 2.};
    for (double offset : hitOffsets) hitErrors.put(offset, new ArrayList<>());
    var hitTimes = s.hits().stream().mapToDouble(h -> h[0]).toArray();
    var recoveryTimes = new ArrayList<Double>();
    double[] recoveredAt = new double[hitTimes.length];
    Arrays.fill(recoveredAt, Double.NaN);

    double end = truth[truth.length - 1][0];
    for (double now = truth[0][0] + LOOP_S; now < end; now += LOOP_S) {
      // Odometry up to now.
      double distance = 0;
      while (odometryIndex + 1 < odometry.length && odometry[odometryIndex + 1][0] <= now) {
        odometryIndex++;
        var o = odometry[odometryIndex];
        var prev = odometry[odometryIndex - 1];
        distance += Math.hypot(o[1] - prev[1], o[2] - prev[2]);
        estimator.updateWithTime(o[0], Rotation2d.fromRadians(o[3]), new Wheels(o[1], o[2], o[3]));
        lastOdometryTime = o[0];
      }
      var o = odometry[odometryIndex];
      var back = odometry[Math.max(0, odometryIndex - 5)];
      double dt = Math.max(1e-6, o[0] - back[0]);
      double speed = Math.hypot(o[1] - back[1], o[2] - back[2]) / dt;
      motion[0] = speed;
      motion[1] = (o[3] - back[3]) / dt;

      // Frames that reached the robot by now.
      while (frameIndex < s.frames().size() && s.frames().get(frameIndex).arrival() <= now) {
        var f = s.frames().get(frameIndex++);
        var estimate =
            new SpotEstimate(
                new SpotEstimate.Candidate(f.pose(), f.error()),
                Optional.empty(),
                f.tags(),
                f.distance(),
                f.area());
        publishers.get(f.camera()).set(estimate, (long) (f.capture() * 1e6));
      }
      nt.waitForListenerQueue(1);

      long startNanos = System.nanoTime();
      clock[0] = now;
      vision.collectInputs();
      List<VisionMeasurement> measurements = vision.drainMeasurements();
      accepted += measurements.size();
      Pose2d pose;
      double trust;
      if (method == Method.TODAY) {
        today.drive(speed * LOOP_S);
        for (var m : measurements) {
          if (m.timestamp() < lastMeasurementTimestamp) {
            dropped++;
            continue;
          }
          lastMeasurementTimestamp = m.timestamp();
          double sinceCapture = speed * Math.max(0., now - m.timestamp());
          double std = today.fuse(m.std(), sinceCapture);
          estimator.addVisionMeasurement(m.pose(), m.timestamp(), VecBuilder.fill(std, std, 1e6));
          estimatorCalls++;
          fused++;
        }
        pose = estimator.getEstimatedPosition();
        trust = today.get();
      } else {
        correction.drive(speed * LOOP_S);
        var frames = new ArrayList<VisionCorrection.Frame>();
        for (var m : measurements) {
          double sinceCapture = speed * Math.max(0., now - m.timestamp());
          frames.add(
              new VisionCorrection.Frame(
                  m.camera(), m.offset(), m.std() + sinceCapture * VisionCorrection.DRIFT_PER_M));
        }
        fused += frames.size();
        correction.update(frames);
        var estimate = estimator.getEstimatedPosition();
        pose = correction.pose(estimate, lastOdometryTime);
        var send = correction.measurementToSend(estimate, lastOdometryTime);
        if (send.isPresent()) {
          estimator.addVisionMeasurement(
              send.orElseThrow(), lastOdometryTime, VecBuilder.fill(1e-6, 1e-6, 1e6));
          estimatorCalls++;
        }
        // Swerve and Trailblazer read the estimator's pose, which should match.
        maxEstimatorMismatch =
            Math.max(
                maxEstimatorMismatch,
                estimator
                    .getEstimatedPosition()
                    .getTranslation()
                    .getDistance(pose.getTranslation()));
        trust = correction.deviation();
      }
      computeMicros.add((System.nanoTime() - startNanos) / 1e3);

      int ti = Math.min(truth.length - 1, (int) Math.round((now - truth[0][0]) * 250));
      var tr = truth[ti];
      double error = Math.hypot(pose.getX() - tr[1], pose.getY() - tr[2]);
      double truthSpeed =
          ti > 5 ? Math.hypot(tr[1] - truth[ti - 5][1], tr[2] - truth[ti - 5][2]) / .02 : 0;
      if (now - truth[0][0] > WARMUP_S) {
        loops++;
        errors.add(error);
        trustCovers.add(error <= trust ? 1. : 0.);
        if (trust <= .5) {
          trustworthyLoops++;
          if (error > .5) falselyTrustworthy++;
        }
        if (previousPose != null) {
          double jitter =
              Math.hypot(
                  (pose.getX() - previousPose.getX()) - (tr[1] - previousTruth[1]),
                  (pose.getY() - previousPose.getY()) - (tr[2] - previousTruth[2]));
          jitters.add(jitter);
          if (truthSpeed < STILL_MPS) stillJitters.add(jitter);
        }
      }
      for (int h = 0; h < hitTimes.length; h++) {
        for (double offset : hitOffsets) {
          if (MathUtil.isNear(now, (hitTimes[h] + offset), LOOP_S / 2)) {
            hitErrors.get(offset).add(error);
          }
        }
        if (now > hitTimes[h] + .1 && Double.isNaN(recoveredAt[h]) && error < .15) {
          recoveredAt[h] = now - hitTimes[h];
          recoveryTimes.add(recoveredAt[h]);
        }
      }
      if (loopRows.isEmpty() || now - loopRows.get(loopRows.size() - 1)[0] >= .1 - 1e-9) {
        loopRows.add(
            new double[] {now, pose.getX(), pose.getY(), tr[1], tr[2], error, trust, o[1], o[2]});
      }
      previousPose = pose;
      previousTruth = tr;
    }

    vision.close();
    statusPublisher.close();
    publishers.values().forEach(StructPublisher::close);
    cameraStatus.forEach(StructPublisher::close);
    nt.close();

    try (var out =
        new PrintWriter(
            Files.newBufferedWriter(
                dir.resolve("loops_" + method.name().toLowerCase(Locale.ROOT) + ".csv")))) {
      out.println("t,x,y,truth_x,truth_y,error,trust,odometry_x,odometry_y");
      for (var row : loopRows) {
        out.printf(
            "%.2f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f%n",
            row[0],
            row[1],
            row[2],
            row[3],
            row[4],
            row[5],
            Double.isFinite(row[6]) ? row[6] : 9,
            row[7],
            row[8]);
      }
    }

    double duration = end - truth[0][0];
    var result = new LinkedHashMap<String, Object>();
    result.put("scenario", s.name());
    result.put("match", s.meta().get("match"));
    result.put("source", s.meta().get("source"));
    result.put("method", method.name().toLowerCase(Locale.ROOT));
    result.put("durationS", duration);
    result.put("distanceM", s.meta().get("distance_m"));
    result.put("framesPublished", s.frames().size());
    result.put("framesPerS", s.frames().size() / duration);
    result.put("framesAccepted", accepted);
    result.put("framesFused", fused);
    result.put("framesDropped", dropped);
    result.put("estimatorCallsPerS", estimatorCalls / duration);
    result.put("errorMeanM", mean(errors));
    result.put("errorMedianM", percentile(errors, .5));
    result.put("errorP95M", percentile(errors, .95));
    result.put("errorMaxM", percentile(errors, 1));
    result.put("jitterMedianM", percentile(jitters, .5));
    result.put("jitterP95M", percentile(jitters, .95));
    result.put("stillJitterMedianM", percentile(stillJitters, .5));
    result.put("stillJitterP95M", percentile(stillJitters, .95));
    var hits = new LinkedHashMap<String, Object>();
    for (double offset : hitOffsets) hits.put(String.valueOf(offset), mean(hitErrors.get(offset)));
    result.put("errorAfterHitM", hits);
    result.put("hitRecoveryMedianS", percentile(recoveryTimes, .5));
    result.put("hitsRecovered", recoveryTimes.size());
    result.put("hits", hitTimes.length);
    result.put("trustCoversErrorShare", mean(trustCovers));
    result.put("trustworthyShare", (double) trustworthyLoops / loops);
    result.put("falselyTrustworthyShare", (double) falselyTrustworthy / loops);
    result.put("computeMeanMicros", mean(computeMicros));
    result.put("computeP99Micros", percentile(computeMicros, .99));
    result.put("estimatorMismatchMaxM", maxEstimatorMismatch);
    return result;
  }

  @BeforeAll
  static void hal() {
    HAL.initialize(500, 0);
  }

  @Test
  void replay() throws IOException {
    var root = Path.of(System.getenv("VISION_REPLAY_DIR"));
    var mapper = new ObjectMapper().enable(SerializationFeature.INDENT_OUTPUT);
    var results = new ArrayList<Map<String, Object>>();
    List<Path> dirs;
    try (Stream<Path> listing = Files.list(root)) {
      dirs = listing.filter(d -> Files.exists(d.resolve("frames.csv"))).sorted().toList();
    }
    for (var dir : dirs) {
      var scenario = load(dir);
      for (var method : Method.values()) {
        var result = run(scenario, method, dir);
        results.add(result);
        System.out.printf(
            "%-22s %-10s median %.3f m  p95 %.3f m  still jitter %.4f m  used %s/%s%n",
            scenario.name(),
            method,
            (double) result.get("errorMedianM"),
            (double) result.get("errorP95M"),
            (double) result.get("stillJitterMedianM"),
            result.get("framesFused"),
            result.get("framesAccepted"));
      }
      mapper.writeValue(root.resolve("results.json").toFile(), results);
    }
  }
}
