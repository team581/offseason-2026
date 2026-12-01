package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.team581.trailblazer3.model.TickResult;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.config.CompAutoField;
import org.junit.jupiter.api.Test;

final class TrailblazerDriverTest {
  private static void assertSpeeds(ChassisSpeeds expected, ChassisSpeeds actual) {
    assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, 1e-12);
    assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, 1e-12);
    assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, 1e-12);
  }

  /**
   * The shared tick must send what the old inline {@code Autos} tick sent: the follower command,
   * directly on the first tick and with the follower's velocity step afterwards.
   */
  @Test
  void sharedTickSendsSameCommandsAsInlineAutoTick() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    var robot = TestRobot.robotManager();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    try {
      robot.localization.resetPose(TrailblazerTrenchAuto.START);
      double[] time = {5.0};
      var shared = TestTrailblazer.create(() -> time[0]);
      var reference = TestTrailblazer.create(() -> time[0]);
      var driver = new TrailblazerDriver(robot, shared, Runnable::run);
      var clearance = CompAutoField.clearance(Alliance.Blue);
      shared.activate(TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT, clearance);
      reference.activate(TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT, clearance);

      boolean sawStep = false;
      for (int i = 0; i < 40; i++) {
        var pose = robot.localization.getPose();
        var measured = robot.swerve.getFieldRelativeSpeeds();
        TickResult expected = reference.update(time[0], pose, measured);

        TickResult actual = driver.drive(TrailblazerDriver.AUTOS, i == 0, true, Alliance.Blue);

        assertSpeeds(expected.commandedFieldSpeeds(), actual.commandedFieldSpeeds());
        assertEquals(
            expected.velocityStep().durationSeconds(),
            actual.velocityStep().durationSeconds(),
            1e-12);
        assertSpeeds(expected.commandedFieldSpeeds(), robot.swerve.getRequestedSpeeds());
        sawStep |= actual.velocityStep().durationSeconds() > 0;
        time[0] += 0.02;
      }
      assertThat(sawStep).isTrue();
    } finally {
      DriverStationSim.setEnabled(false);
      DriverStationSim.setAutonomous(false);
      DriverStationSim.notifyNewData();
    }
  }
}
