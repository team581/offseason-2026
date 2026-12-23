package com.team581.trailblazer3.preview;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.math.DrivetrainLimits;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.TrajectorySample;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

final class SwervePlantTest {
  /** A strafe to the robot's left from a standstill, wheels pointing forward. */
  public static final class StrafeAuto {
    public static final Pose2d START = new Pose2d(2.0, 2.0, Rotation2d.kZero);

    public static final AutoSegment STRAFE_SEGMENT =
        Trailblazer.segment("strafe").point(new Pose2d(2.0, 4.0, Rotation2d.kZero)).build();
  }

  private static final double DT = 0.020;

  private static final TrailblazerConfig CONFIG = TrailblazerConfig.COMP_BOT;

  /**
   * Drives to a pose with the plant run five times per robot loop, and returns how long it takes.
   * {@code ramped} spreads each command change over the loop like the robot's interpolated request;
   * otherwise the whole command arrives at once, like in the preview.
   */
  private static double drive(Pose2d end, boolean ramped) {
    int parts = 5;
    var plant = new SwervePlant(CONFIG, DT / parts);
    var follower = new Follower(CONFIG, DT);
    var pose = new Pose2d(2, 2, Rotation2d.kZero);
    follower.activate(follower.plan(Trailblazer.segment("drive").point(end).build(), pose));
    var last = new ChassisSpeeds();
    for (int i = 0; i < 300; i++) {
      var command =
          follower
              .update(i * DT, pose, plant.fieldSpeeds(pose.getRotation()))
              .commandedFieldSpeeds();
      if (follower.atGoal()) {
        return i * DT;
      }
      for (int part = 1; part <= parts; part++) {
        double share = ramped ? (part - 0.5) / parts : 1;
        plant.step(last.plus(command.minus(last).times(share)), pose.getRotation());
        var speeds = plant.fieldSpeeds(pose.getRotation());
        pose =
            new Pose2d(
                pose.getX() + speeds.vxMetersPerSecond * DT / parts,
                pose.getY() + speeds.vyMetersPerSecond * DT / parts,
                pose.getRotation()
                    .plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * DT / parts)));
      }
      last = command;
    }
    return Double.NaN;
  }

  private static void settle(SwervePlant plant, ChassisSpeeds command, Rotation2d heading) {
    for (int i = 0; i < 200; i++) {
      plant.step(command, heading);
    }
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void matchPointsWheelsAlongAPushedRobot() {
    var plant = new SwervePlant(CONFIG, DT);
    var heading = Rotation2d.fromDegrees(30);
    var pushed = new ChassisSpeeds(0.4, -0.7, 0.5);
    plant.match(pushed, heading);
    var speeds = plant.fieldSpeeds(heading);
    assertThat(speeds.vxMetersPerSecond).isCloseTo(0.4, within(1e-9));
    assertThat(speeds.vyMetersPerSecond).isCloseTo(-0.7, within(1e-9));
    assertThat(speeds.omegaRadiansPerSecond).isCloseTo(0.5, within(1e-9));
  }

  @Test
  void modulesTurnNoFasterThanTheSteerMotor() {
    var plant = new SwervePlant(CONFIG, DT);
    double steerRate = DrivetrainLimits.derive(CONFIG, DT).steerRate();
    plant.step(new ChassisSpeeds(0, 1.0, 0), Rotation2d.kZero);
    for (double angle : plant.angles()) {
      assertThat(Math.abs(angle)).isCloseTo(steerRate * DT, within(1e-9));
    }
    // A wheel that has not finished turning pushes along where it points, partly forward.
    var speeds = plant.fieldSpeeds(Rotation2d.kZero);
    double turned = steerRate * DT;
    assertThat(turned).isLessThan(Math.PI / 2);
    assertThat(speeds.vxMetersPerSecond / speeds.vyMetersPerSecond)
        .isCloseTo(1 / Math.tan(turned), within(1e-9));
    settle(plant, new ChassisSpeeds(0, 1.0, 0), Rotation2d.kZero);
    assertThat(plant.fieldSpeeds(Rotation2d.kZero).vyMetersPerSecond).isCloseTo(1.0, within(1e-6));
  }

  @Test
  void previewModelsWheelsTurningAndRecordsModuleStates() {
    var request =
        new PreviewRequest(
            StrafeAuto.class.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));
    var result = PreviewRunner.run(StrafeAuto.class, request, () -> {});
    var samples = result.trajectory();
    assertThat(samples).isNotEmpty();
    TrajectorySample first = samples.get(0);
    assertThat(first.commandedModules()).hasSize(8);
    assertThat(first.achievedModules()).hasSize(8);
    // The wheels start forward and the plant turns them toward the 90° strafe at the steer rate.
    var moving =
        samples.stream().filter(s -> s.achievedSpeedMetersPerSec() > 0.3).findFirst().orElseThrow();
    for (int i = 0; i < 4; i++) {
      assertThat(Math.abs(Math.IEEEremainder(moving.achievedModules().get(2 * i), Math.PI)))
          .isCloseTo(Math.PI / 2, within(0.15));
    }
    assertThat(result.robotFootprint().bumperLengthMeters()).isEqualTo(0.8312);
    assertThat(result.robotFootprint().bumperWidthMeters()).isEqualTo(0.8817);
    assertThat(result.robotFootprint().modulePositionsMeters()).hasSize(4);
    assertThat(result.robotFootprint().modulePositionsMeters().get(0).get(1))
        .isCloseTo(CONFIG.robot().modulePositionsMeters().get(0).getY(), within(1e-6));
  }

  @Test
  void pureSpinPointsEveryModuleAlongTheCircle() {
    var plant = new SwervePlant(CONFIG, DT);
    var out = new double[8];
    double omega = 2.0;
    plant.commanded(new ChassisSpeeds(0, 0, omega), Rotation2d.kZero, out);
    var positions = CONFIG.robot().modulePositionsMeters();
    for (int i = 0; i < 4; i++) {
      var r = positions.get(i);
      double wx = out[2 * i + 1] * Math.cos(out[2 * i]);
      double wy = out[2 * i + 1] * Math.sin(out[2 * i]);
      assertThat(wx * r.getX() + wy * r.getY()).isCloseTo(0, within(1e-9));
      assertThat(Math.hypot(wx, wy)).isCloseTo(omega * r.getNorm(), within(1e-9));
    }
    settle(plant, new ChassisSpeeds(0, 0, omega), Rotation2d.kZero);
    var speeds = plant.fieldSpeeds(Rotation2d.kZero);
    assertThat(speeds.omegaRadiansPerSecond).isCloseTo(omega, within(1e-6));
    assertThat(Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond))
        .isCloseTo(0, within(1e-6));
  }

  @Test
  void pureStrafePointsEveryModuleSidewaysAtTheSameSpeed() {
    var plant = new SwervePlant(CONFIG, DT);
    var out = new double[8];
    plant.commanded(new ChassisSpeeds(0, 1.5, 0), Rotation2d.kZero, out);
    for (int i = 0; i < 4; i++) {
      assertThat(Math.abs(out[2 * i])).isCloseTo(Math.PI / 2, within(1e-9));
      assertThat(Math.abs(out[2 * i + 1])).isCloseTo(1.5, within(1e-9));
    }
  }

  @Test
  void rampingEachCommandLikeTheRobotIsNoSlowerThanThePreview() {
    for (var end :
        ImmutableList.of(
            new Pose2d(5, 2, Rotation2d.kZero),
            new Pose2d(2, 5, Rotation2d.fromDegrees(170)),
            new Pose2d(2.05, 2, Rotation2d.fromDegrees(-120)))) {
      double stepped = drive(end, false);
      assertThat(drive(end, true)).isBetween(stepped - 0.05, stepped + 1e-9);
    }
  }

  @Test
  void sameInputsGiveTheSameResult() {
    var request =
        new PreviewRequest(
            StrafeAuto.class.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));
    var a = PreviewRunner.run(StrafeAuto.class, request, () -> {}).trajectory();
    var b = PreviewRunner.run(StrafeAuto.class, request, () -> {}).trajectory();
    assertThat(a).hasSameSizeAs(b);
    for (int i = 0; i < a.size(); i++) {
      assertThat(a.get(i).x()).isEqualTo(b.get(i).x());
      assertThat(a.get(i).achievedModules()).containsExactlyElementsOf(b.get(i).achievedModules());
    }
  }

  @Test
  void spinningWhileDrivingDoesNotSkewThePath() {
    // The carpet lag is fitted in the field frame, so a robot spinning at a steady rate while
    // driving straight keeps going straight instead of drifting the way it turns.
    var plant = new SwervePlant(CONFIG, DT);
    var command = new ChassisSpeeds(2.0, 0.0, 3.0);
    double heading = 0.0;
    ChassisSpeeds speeds = new ChassisSpeeds();
    for (int i = 0; i < 100; i++) {
      var now = Rotation2d.fromRadians(heading);
      plant.step(command, now);
      speeds = plant.fieldSpeeds(now);
      heading += speeds.omegaRadiansPerSecond * DT;
    }
    assertThat(speeds.vxMetersPerSecond).isCloseTo(2.0, within(0.05));
    assertThat(speeds.vyMetersPerSecond).isCloseTo(0.0, within(0.05));
    assertThat(speeds.omegaRadiansPerSecond).isCloseTo(3.0, within(0.05));
  }

  @Test
  void wheelSpeedChangesNoFasterThanTheDriveMotor() {
    var plant = new SwervePlant(CONFIG, DT);
    var limits = DrivetrainLimits.derive(CONFIG, DT);
    plant.step(new ChassisSpeeds(4.0, 0, 0), Rotation2d.kZero);
    double first = plant.fieldSpeeds(Rotation2d.kZero).vxMetersPerSecond;
    assertThat(first).isCloseTo(limits.moduleMotor(0) * DT, within(1e-9));
    // Without the motor cap the lag alone would be far faster.
    double lagOnly = 4.0 * -Math.expm1(-DT / CONFIG.carpet().driveResponseLagSeconds());
    assertThat(first).isLessThan(lagOnly);
  }
}
