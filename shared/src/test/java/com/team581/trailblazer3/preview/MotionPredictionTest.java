package com.team581.trailblazer3.preview;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.google.common.primitives.ImmutableDoubleArray;
import com.team581.trailblazer3.ModuleSnapshot;
import com.team581.trailblazer3.MotionPrediction;
import com.team581.trailblazer3.MotionPrediction.Source;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.math.Follower;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/**
 * Checks the prediction against {@link SwervePlant}, which is separate code and is given different
 * numbers than the prediction expects, as a real robot would be.
 */
final class MotionPredictionTest {
  /** How wrong the first prediction of a drive was, knowing the wheels and not. */
  private record Errors(
      double position, double heading, double chassisPosition, double chassisHeading) {}

  private static final double DT = 0.02;
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.kZero);

  /** Follows a path on a robot like {@code real} and measures the first prediction it makes. */
  private static Errors drive(
      TrailblazerConfig expected, TrailblazerConfig real, String wheels, Pose2d end) {
    var plant = new SwervePlant(real, DT);
    plant.seed(new ModuleStart(wheels, ImmutableList.of(), ImmutableList.of()));
    var follower = new Follower(expected, DT);
    follower.activate(follower.plan(Trailblazer.segment("predicted").point(end).build(), START));
    var prediction = new MotionPrediction(expected, DT);
    var pose = START;
    for (int i = 0; i <= MotionPrediction.HORIZON_LOOPS; i++) {
      double time = i * DT;
      var speeds = plant.fieldSpeeds(pose.getRotation());
      var command = follower.update(time, pose, speeds).commandedFieldSpeeds();
      prediction.observe(time, pose, speeds, measure(plant, time), command);
      plant.step(command, pose.getRotation());
      pose = move(pose, plant.fieldSpeeds(pose.getRotation()));
    }
    return new Errors(
        prediction.positionError(),
        prediction.headingError(),
        prediction.chassisPositionError(),
        prediction.chassisHeadingError());
  }

  private static ModuleSnapshot measure(SwervePlant plant, double time) {
    var states = new double[2 * plant.moduleCount()];
    plant.states(states);
    var angles = new double[plant.moduleCount()];
    var speeds = new double[plant.moduleCount()];
    for (int i = 0; i < angles.length; i++) {
      angles[i] = states[2 * i];
      speeds[i] = states[2 * i + 1];
    }
    var robot = plant.fieldSpeeds(Rotation2d.kZero);
    return new ModuleSnapshot(
        time,
        ImmutableDoubleArray.copyOf(angles),
        ImmutableDoubleArray.copyOf(speeds),
        robot.vxMetersPerSecond,
        robot.vyMetersPerSecond,
        robot.omegaRadiansPerSecond);
  }

  private static Pose2d move(Pose2d pose, ChassisSpeeds speeds) {
    return new Pose2d(
        pose.getX() + speeds.vxMetersPerSecond * DT,
        pose.getY() + speeds.vyMetersPerSecond * DT,
        pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * DT)));
  }

  private static Source observe(
      MotionPrediction prediction, double time, @Nullable ModuleSnapshot modules) {
    prediction.observe(time, START, new ChassisSpeeds(), modules, new ChassisSpeeds(1, 0, 0));
    return prediction.source();
  }

  /** A robot whose wheels steer {@code steer} and respond {@code lag} times as slowly. */
  private static TrailblazerConfig robotWith(TrailblazerConfig config, double steer, double lag) {
    var r = config.robot();
    var c = config.carpet();
    return new TrailblazerConfig(
        new TrailblazerConfig.Robot(
            r.massKg(),
            r.yawMoiKgMetersSq(),
            r.wheelRadiusMeters(),
            r.driveGearRatio(),
            r.steerGearRatio() * steer,
            r.modulePositionsMeters(),
            r.driveMotor(),
            r.steerMotor(),
            r.slipCurrentAmps(),
            r.staticFrictionVolts()),
        new TrailblazerConfig.Carpet(
            c.frictionLimit(),
            c.maxBrakingDeceleration(),
            c.driveResponseLagSeconds() * lag,
            c.headingP(),
            c.headingD()));
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  /**
   * Knowing the wheels helps the first 0.1 s of a misaligned start by a millimeter or two. How fast
   * the drive responds matters more: with that wrong, a drive that is faster than expected can even
   * hide the wheels' delay.
   */
  @Test
  void knowingTheWheelsPredictsAMisalignedStartBetterOnARobotItWasNotTunedFor() {
    var ends =
        ImmutableList.of(
            new Pose2d(5, 2, Rotation2d.kZero),
            new Pose2d(2, 5, Rotation2d.kZero),
            new Pose2d(2, 5, Rotation2d.fromDegrees(170)),
            new Pose2d(4, 4, Rotation2d.fromDegrees(-90)));
    for (var config :
        ImmutableList.of(
            TrailblazerConfig.COMP_BOT,
            TrailblazerConfig.OFFSEASON_BOT,
            TrailblazerConfig.NEW_MEMBER_BOT)) {
      double[] all = new double[4];
      for (double steer : new double[] {0.8, 1.0, 1.5}) {
        for (double lag : new double[] {0.8, 1.0, 1.25}) {
          var real = robotWith(config, steer, lag);
          double[] sums = new double[4];
          for (var wheels : ImmutableList.of("FORWARD", "SIDEWAYS", "TANGENT", "X")) {
            for (var end : ends) {
              var errors = drive(config, real, wheels, end);
              sums[0] += errors.position();
              sums[1] += errors.chassisPosition();
              sums[2] += errors.heading();
              sums[3] += errors.chassisHeading();
            }
          }
          if (lag == 1.0) {
            assertThat(sums[0]).isLessThan(0.8 * sums[1]);
          }
          for (int i = 0; i < all.length; i++) {
            all[i] += sums[i];
          }
        }
      }
      assertThat(all[0]).isLessThan(all[1]);
      assertThat(all[2]).isLessThan(all[3]);
    }
  }

  @Test
  void staleWheelsAreCarriedOnBrieflyThenGuessedFromTheRobot() {
    var config = TrailblazerConfig.COMP_BOT;
    var prediction = new MotionPrediction(config, DT);
    var modules = measure(new SwervePlant(config, DT), 0);

    assertThat(observe(prediction, 0, modules)).isEqualTo(Source.MODULES);
    assertThat(observe(prediction, 0.02, modules)).isEqualTo(Source.MODULES);
    assertThat(observe(prediction, 0.06, modules)).isEqualTo(Source.PROPAGATED);
    assertThat(observe(prediction, 0.12, null)).isEqualTo(Source.PROPAGATED);
    assertThat(observe(prediction, 0.14, null)).isEqualTo(Source.CHASSIS);
    // A clock that jumps starts the prediction over.
    assertThat(observe(prediction, 0.10, null)).isEqualTo(Source.CHASSIS);
    assertThat(prediction.positionError()).isNaN();
  }

  @Test
  void unusableWheelsAreNotTrusted() {
    var config = TrailblazerConfig.COMP_BOT;
    var three = ImmutableDoubleArray.of(0, 0, 0);
    var four = ImmutableDoubleArray.of(0, 0, 0, Double.NaN);
    var prediction = new MotionPrediction(config, DT);
    assertThat(observe(prediction, 0, new ModuleSnapshot(0, three, three, 0, 0, 0)))
        .isEqualTo(Source.CHASSIS);
    assertThat(observe(prediction, 0.02, new ModuleSnapshot(0.02, four, four, 0, 0, 0)))
        .isEqualTo(Source.CHASSIS);
  }
}
