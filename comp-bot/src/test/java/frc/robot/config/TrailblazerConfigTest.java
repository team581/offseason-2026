package frc.robot.config;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.generated.CompTunerConstants;
import org.junit.jupiter.api.Test;

/** Trailblazer's copy of the comp bot's drivetrain must match the swerve constants. */
final class TrailblazerConfigTest {
  @Test
  void compBotMatchesTunerConstants() {
    var robot = TrailblazerConfig.COMP_BOT.robot();
    var frontLeft = CompTunerConstants.FrontLeft;
    var modules =
        ImmutableList.of(
            CompTunerConstants.FrontLeft,
            CompTunerConstants.FrontRight,
            CompTunerConstants.BackLeft,
            CompTunerConstants.BackRight);

    assertThat(robot.wheelRadiusMeters()).isEqualTo(frontLeft.WheelRadius);
    assertThat(robot.driveGearRatio()).isEqualTo(frontLeft.DriveMotorGearRatio);
    assertThat(robot.steerGearRatio()).isEqualTo(frontLeft.SteerMotorGearRatio);
    assertThat(robot.slipCurrentAmps()).isEqualTo(frontLeft.SlipCurrent);
    assertThat(robot.modulePositionsMeters())
        .containsExactlyElementsOf(
            modules.stream()
                .map(module -> new Translation2d(module.LocationX, module.LocationY))
                .toList());
  }
}
