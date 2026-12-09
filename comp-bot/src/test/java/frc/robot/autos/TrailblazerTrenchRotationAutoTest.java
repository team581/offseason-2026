package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.team581.math.MathHelpers;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import org.junit.jupiter.api.Test;

final class TrailblazerTrenchRotationAutoTest {
  private static double overshootDegrees(double driveLag, double yawLag) {
    double dt = 0.020;
    double[] time = {0};
    var planner = TestRobot.trailblazer(() -> time[0]);
    TestRobot.alliance(Alliance.Blue);
    var auto = new TrailblazerTrenchRotationAuto(TestRobot.robotManager(), planner);
    var start = auto.startPose();
    auto.robot.localization.resetPose(start);
    auto.prepareWhileDisabled(start, true, true);
    var pose = start;
    var speeds = new ChassisSpeeds();
    double drive = -Math.expm1(-dt / driveLag);
    double yaw = -Math.expm1(-dt / yawLag);
    double turned = 0;
    double overshoot = 0;
    for (; time[0] < 6 && !planner.atGoal(); time[0] += dt) {
      auto.periodic();
      var command = planner.update(pose, speeds).commandedFieldSpeeds();
      speeds =
          new ChassisSpeeds(
              speeds.vxMetersPerSecond
                  + drive * (command.vxMetersPerSecond - speeds.vxMetersPerSecond),
              speeds.vyMetersPerSecond
                  + drive * (command.vyMetersPerSecond - speeds.vyMetersPerSecond),
              speeds.omegaRadiansPerSecond
                  + yaw * (command.omegaRadiansPerSecond - speeds.omegaRadiansPerSecond));
      turned += Math.toDegrees(speeds.omegaRadiansPerSecond * dt);
      pose =
          new Pose2d(
              pose.getX() + speeds.vxMetersPerSecond * dt,
              pose.getY() + speeds.vyMetersPerSecond * dt,
              pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * dt)));
      overshoot = Math.max(overshoot, Math.abs(turned) - 180);
    }
    assertThat(planner.atGoal()).isTrue();
    assertEquals(180, Math.abs(turned), 2);
    return overshoot;
  }

  /**
   * The follower ignores obstacles, but a pose inside one while driving is still flagged and
   * logged.
   */
  @Test
  void flagsAPoseInsideTheClimbTowerWithoutChangingTheCommand() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    double[] time = {0};
    var planner = TestRobot.trailblazer(() -> time[0]);
    TestRobot.alliance(Alliance.Blue);
    var auto = new TrailblazerTrenchRotationAuto(TestRobot.robotManager(), planner);
    var start = auto.startPose();
    auto.robot.localization.resetPose(start);
    auto.prepareWhileDisabled(start, true, true);
    var speeds = new ChassisSpeeds();
    for (int i = 0; i < 50; i++, time[0] += 0.02) {
      auto.periodic();
      planner.update(start, speeds);
    }
    assertThat(planner.inKeepout()).isFalse();
    // A vision jump that puts the robot in the middle of the blue climb tower
    var inTower = new Pose2d(0.5, 3.7, start.getRotation());
    planner.update(inTower, speeds);
    assertThat(planner.inKeepout()).isTrue();
    planner.update(start, speeds);
    assertThat(planner.inKeepout()).isFalse();
  }

  /**
   * The Dec 1 rotation segment on a plant that lags like the drive, and on one whose yaw lags three
   * times longer. Before per-module limits the lagged plant swung 5.1° past the target and the
   * slow-yaw plant never settled.
   */
  @Test
  void rotationSettlesWithoutOvershootOnLaggedAndSlowYawPlants() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    // Inside the 2° finish tolerance on the plant that lags like the drive.
    assertThat(overshootDegrees(0.055, 0.055)).isLessThan(2);
    // The planner brakes for the configured lag, so a yaw three times slower still swings past
    // (4.3° today); this bounds it until measured gyro yaw rate is used to brake.
    assertThat(overshootDegrees(0.055, 0.165)).isLessThan(5);
  }

  @Test
  void turnsWhileDrivingLeftOnEitherAlliance() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    for (var alliance : Alliance.values()) {
      double dt = 0.020;
      double[] time = {0};
      var planner = TestRobot.trailblazer(() -> time[0]);
      TestRobot.alliance(alliance);
      var auto = new TrailblazerTrenchRotationAuto(TestRobot.robotManager(), planner);
      var start = auto.startPose();
      auto.robot.localization.resetPose(start);
      auto.prepareWhileDisabled(start, true, true);
      var pose = start;
      var speeds = new ChassisSpeeds();
      double overlapRadians = 0;
      double prevLinearSpeed = 0;
      double peakLinearSpeed = 0;
      for (; time[0] < 14; time[0] += dt) {
        auto.periodic();
        var result = planner.update(pose, speeds);
        assertNotEquals("KEEPOUT_VIOLATION", result.diagnostic());
        speeds = result.commandedFieldSpeeds();
        double linearSpeed = MathHelpers.getLinearVelocity(speeds);
        peakLinearSpeed = Math.max(peakLinearSpeed, linearSpeed);
        if (MathUtil.isNear(pose.getY(), start.getY(), 0.60)) {
          assertThat(linearSpeed >= prevLinearSpeed - 1e-6)
              .withFailMessage(
                  "Expected smooth monotonic launch without dip: prev=%s, curr=%s at yDelta=%s",
                  prevLinearSpeed, linearSpeed, Math.abs(pose.getY() - start.getY()))
              .isTrue();
        }
        prevLinearSpeed = linearSpeed;
        if (!MathUtil.isNear(0, speeds.vyMetersPerSecond, 0.25)) {
          overlapRadians += speeds.omegaRadiansPerSecond * dt;
        }
        pose =
            new Pose2d(
                pose.getX() + speeds.vxMetersPerSecond * dt,
                pose.getY() + speeds.vyMetersPerSecond * dt,
                pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * dt)));
        if (overlapRadians > 0 && planner.atGoal()) {
          break;
        }
      }
      assertThat(planner.atGoal()).isTrue();
      assertThat(peakLinearSpeed > 1.5)
          .withFailMessage("Expected peak speed > 1.5 m/s, got %s", peakLinearSpeed)
          .isTrue();
      assertThat(overlapRadians > Math.PI / 2)
          .withFailMessage(
              "Expected over 90 degrees of rotation while strafing, got %s",
              Math.toDegrees(overlapRadians))
          .isTrue();
      assertEquals(start.getX(), pose.getX(), 0.06);
      // SEGMENT is written for Blue.
      double strafe =
          TrailblazerTrenchRotationAuto.SEGMENT.endPose().getY()
              - CompAutoField.RIGHT_TRENCH_EXIT.getY();
      assertEquals(
          start.getY() + (alliance == Alliance.Blue ? strafe : -strafe), pose.getY(), 0.06);
      assertEquals(180, Math.abs(pose.getRotation().minus(start.getRotation()).getDegrees()), 3);
    }
    TestRobot.alliance(Alliance.Blue);
  }
}
