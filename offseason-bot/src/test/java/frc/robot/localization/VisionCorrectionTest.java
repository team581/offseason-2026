package frc.robot.localization;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.data.Offset.offset;

import com.google.common.collect.ImmutableList;
import com.google.common.collect.Lists;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.localization.VisionCorrection.Frame;
import org.junit.jupiter.api.Test;

final class VisionCorrectionTest {
  private static Frame frame(String camera, double x, double y, double std) {
    return new Frame(camera, new Translation2d(x, y), std);
  }

  @Test
  void differentCamerasCombine() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", .1, 0, .1), frame("b", .3, 0, .1)));
    assertThat(correction.get().getX()).isCloseTo(.2, offset(1e-12));
    assertThat(correction.deviation()).isCloseTo(.1 / Math.sqrt(2), offset(1e-12));
  }

  @Test
  void equallyGoodMeasurementMovesHalfway() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", 0, 0, .1)));
    correction.update(ImmutableList.of(frame("a", .2, 0, .1)));
    assertThat(correction.get().getX()).isCloseTo(.1, offset(1e-12));
    assertThat(correction.deviation()).isCloseTo(.1, offset(1e-12));
  }

  @Test
  void estimatorPoseMatchesTheCorrection() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", .4, .1, .1)));
    // The estimator has only odometry so far.
    var odometry = new Pose2d(2, 3, Rotation2d.kCCW_Pi_2);
    var sent = correction.measurementToSend(odometry, 1.);
    assertThat(sent).isPresent();
    assertThat(sent.orElseThrow().getTranslation().getDistance(new Translation2d(2.4, 3.1)))
        .isLessThan(1e-12);
    assertThat(sent.orElseThrow().getRotation()).isEqualTo(odometry.getRotation());
    // Nothing changed, so nothing new to send.
    assertThat(correction.measurementToSend(sent.orElseThrow(), 1.02)).isEmpty();

    // Later estimator poses include the correction; the one it was computed from doesn't.
    var later = new Pose2d(2.9, 3.1, Rotation2d.kCCW_Pi_2);
    assertThat(correction.odometry(later, 1.1).getTranslation().getX())
        .isCloseTo(2.5, offset(1e-12));
    assertThat(correction.odometry(odometry, 1.).getTranslation().getX())
        .isCloseTo(2., offset(1e-12));
    assertThat(correction.pose(later, 1.1).getTranslation().getX()).isCloseTo(2.9, offset(1e-12));
  }

  @Test
  void frameOrderDoesNotMatter() {
    var frames =
        ImmutableList.of(frame("a", .1, .05, .1), frame("b", .3, 0, .2), frame("a", .12, 0, .3));
    var forward = new VisionCorrection();
    forward.update(frames);
    var backward = new VisionCorrection();
    backward.update(Lists.reverse(frames));
    assertThat(backward.get().getDistance(forward.get())).isLessThan(1e-12);
  }

  @Test
  void framesFromOneCameraCountOnce() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", .1, 0, .1), frame("a", .3, 0, .1)));
    assertThat(correction.get().getX()).isCloseTo(.2, offset(1e-12));
    assertThat(correction.deviation()).isCloseTo(.1, offset(1e-12));
  }

  @Test
  void oneCameraSurprisedInARowMeansTheRobotWasHit() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", 0, 0, .05)));
    var hit = ImmutableList.of(frame("a", .5, 0, .05));
    assertThat(correction.update(hit)).isFalse();
    assertThat(correction.update(hit)).isFalse();
    assertThat(correction.update(hit)).isTrue();
    // The pose was .05 m sure and vision says .5 m: trust drops to the disagreement first, so the
    // pose moves almost all the way.
    assertThat(correction.get().getX()).isGreaterThan(.49);
  }

  @Test
  void oneSurprisingLoopIsIgnored() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", 0, 0, .05)));
    assertThat(correction.update(ImmutableList.of(frame("a", 1, 0, .05)))).isFalse();
    assertThat(correction.get().getX()).isCloseTo(0, offset(1e-12));
    // Agreeing again clears the surprise.
    assertThat(correction.update(ImmutableList.of(frame("a", .01, 0, .05)))).isTrue();
    assertThat(correction.update(ImmutableList.of(frame("a", 1, 0, .05)))).isFalse();
  }

  @Test
  void onlyDrivingLowersTrust() {
    var correction = new VisionCorrection();
    correction.reset(true);
    assertThat(correction.isTrustworthy()).isTrue();
    correction.drive(2.);
    assertThat(correction.deviation()).isCloseTo(.6, offset(1e-12));
    assertThat(correction.isTrustworthy()).isFalse();
    correction.drive(8.);
    assertThat(correction.isLost()).isTrue();
  }

  @Test
  void staleEstimatorStateIsNotSentTwice() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", .4, 0, .1)));
    correction.measurementToSend(Pose2d.kZero, 1.);
    correction.update(ImmutableList.of(frame("a", .5, 0, .1)));
    assertThat(correction.measurementToSend(Pose2d.kZero, 1.)).isEmpty();
    assertThat(correction.measurementToSend(new Pose2d(.4, 0, Rotation2d.kZero), 1.004))
        .isPresent();
  }

  @Test
  void twoCamerasSurprisedTogetherAreBelievedAtOnce() {
    var correction = new VisionCorrection();
    correction.update(ImmutableList.of(frame("a", 0, 0, .05)));
    assertThat(correction.update(ImmutableList.of(frame("a", .5, 0, .05), frame("b", .5, 0, .05))))
        .isTrue();
    assertThat(correction.get().getX()).isGreaterThan(.49);
  }

  @Test
  void unseededPoseTakesTheFirstMeasurementWhole() {
    var correction = new VisionCorrection();
    assertThat(correction.isLost()).isTrue();
    assertThat(correction.update(ImmutableList.of(frame("a", .3, -.2, .2)))).isTrue();
    assertThat(correction.get().getX()).isCloseTo(.3, offset(1e-12));
    assertThat(correction.get().getY()).isCloseTo(-.2, offset(1e-12));
    assertThat(correction.deviation()).isCloseTo(.2, offset(1e-12));
    assertThat(correction.isTrustworthy()).isTrue();
  }
}
