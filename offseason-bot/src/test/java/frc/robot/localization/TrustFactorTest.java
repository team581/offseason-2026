package frc.robot.localization;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.data.Offset.offset;

import frc.robot.swerve.Swerve;
import org.junit.jupiter.api.Test;

final class TrustFactorTest {
  /** How far the estimator moves the pose toward a measurement sent with this std dev. */
  private static double gain(double std) {
    return Swerve.TRANSLATION_STD_DEV / (Swerve.TRANSLATION_STD_DEV + std);
  }

  @Test
  void equallyGoodMeasurementMovesThePoseHalfway() {
    var trust = new TrustFactor();
    trust.reset(true);
    trust.fuse(.1);
    assertThat(gain(trust.fuse(.1))).isCloseTo(.5, offset(1e-12));
  }

  @Test
  void onlyDrivingLowersTrust() {
    var trust = new TrustFactor();
    trust.reset(true);
    assertThat(trust.isTrustworthy()).isTrue();
    trust.drive(0.);
    assertThat(trust.get()).isCloseTo(.5, offset(1e-12));
    trust.drive(2.);
    assertThat(trust.get()).isCloseTo(.6, offset(1e-12));
    assertThat(trust.isTrustworthy()).isFalse();
    trust.drive(8.);
    assertThat(trust.isLost()).isTrue();
  }

  @Test
  void unseededPoseTakesTheFirstMeasurementWhole() {
    var trust = new TrustFactor();
    assertThat(trust.isLost()).isTrue();
    assertThat(gain(trust.fuse(.2))).isEqualTo(1.);
    assertThat(trust.isTrustworthy()).isTrue();
  }

  @Test
  void unsurePoseMovesToAGoodMeasurementAndSurePoseIgnoresABadOne() {
    var trust = new TrustFactor();
    trust.reset(true);
    assertThat(gain(trust.fuse(.05))).isCloseTo(.25 / (.25 + .0025), offset(1e-12));
    assertThat(trust.get()).isEqualTo(.05);
    assertThat(gain(trust.fuse(1.))).isCloseTo(.0025 / (.0025 + 1.), offset(1e-12));
    assertThat(trust.get()).isEqualTo(.05); // a worse measurement doesn't lower trust
  }
}
