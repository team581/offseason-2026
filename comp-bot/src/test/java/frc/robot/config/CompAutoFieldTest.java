package frc.robot.config;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import org.junit.jupiter.api.Test;

final class CompAutoFieldTest {
  private static void assertSamePose(Pose2d actual, Pose2d expected) {
    assertThat(actual.getX()).isCloseTo(expected.getX(), within(1e-9));
    assertThat(actual.getY()).isCloseTo(expected.getY(), within(1e-9));
    assertThat(actual.getRotation().minus(expected.getRotation()).getRadians())
        .isCloseTo(0, within(1e-9));
  }

  /** The shot used to be written as 1800°, which is the same way as 0°, not 180°. */
  @Test
  void hubShotFacesTheHubLikeFiveFullTurns() {
    var shot = CompAutoField.HUB_FRONT_SHOT;
    assertSamePose(shot, new Pose2d(shot.getTranslation(), Rotation2d.fromDegrees(1800)));

    var towardHub = FieldUtil.BLUE_HUB_TRANSLATION.minus(shot.getTranslation()).getAngle();
    assertThat(shot.getRotation().minus(towardHub).getDegrees()).isCloseTo(0, within(1e-9));
  }

  @Test
  void pointsRelativeToTheHubShotComeFromTheAllianceWall() {
    var shot = CompAutoField.HUB_FRONT_SHOT;
    var segment = Trailblazer.segment("hub").relativeTo(shot).point(-1, 0).point(0, 0, 180).build();

    assertThat(segment.goals().get(0).pose().getX()).isCloseTo(shot.getX() - 1, within(1e-9));
    assertSamePose(segment.endPose(), shot.plus(new Transform2d(0, 0, Rotation2d.k180deg)));
  }
}
