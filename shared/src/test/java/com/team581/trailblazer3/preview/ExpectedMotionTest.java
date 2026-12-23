package com.team581.trailblazer3.preview;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.DisturbanceEvent;
import com.team581.trailblazer3.preview.PreviewSchema.MotionSample;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

final class ExpectedMotionTest {
  public static final class FourStepAuto {
    public static final Pose2d START = new Pose2d(2.0, 2.0, Rotation2d.kZero);

    public static final AutoSegment OUT_SEGMENT =
        Trailblazer.segment("out").point(4.5, 2.0, 0).endSpeed(1.5).build();

    public static final AutoSegment STOP_SEGMENT =
        Trailblazer.segment("stop").point(6.0, 2.3, 90).build();

    public static final AutoSegment SPIN_SEGMENT =
        Trailblazer.segment("spin").point(6.0, 2.3, 210).build();

    public static final AutoSegment LOOP_SEGMENT =
        Trailblazer.segment("loop").point(4.0, 2.3).within(0.3).point(6.0, 2.3, 210).build();
  }

  private static final DisturbanceEvent PUSH =
      new DisturbanceEvent(
          "push", true, "PUSH", "FIELD", 0.4, 0.1, 0.0, 0.3, 10.0, 0.0, 1.0, 0.0, false);

  private static List<MotionSample> of(String segment, List<MotionSample> samples) {
    return samples.stream().filter(sample -> sample.segmentId().equals(segment)).toList();
  }

  private static ModuleStart preset(String name) {
    return new ModuleStart(name, ImmutableList.of(), ImmutableList.of());
  }

  private static PreviewResult run(ModuleStart wheels, DisturbanceEvent... disturbances) {
    return PreviewRunner.run(
        FourStepAuto.class,
        new PreviewRequest(
            FourStepAuto.class.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.copyOf(disturbances),
            PreviewSchema.AlignOptions.DEFAULT,
            DriveProfile.NONE,
            null,
            wheels),
        () -> {});
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void aPushChangesTheLivePredictionButNotTheExpectedMotion() {
    var calm = run(ModuleStart.FORWARD).motion();
    var pushed = run(ModuleStart.FORWARD, PUSH).motion();
    assertThat(of("out", pushed.expected())).containsExactlyElementsOf(of("out", calm.expected()));
    assertThat(of("out", pushed.reference()))
        .containsExactlyElementsOf(of("out", calm.reference()));
    assertThat(of("out", pushed.live())).isNotEqualTo(of("out", calm.live()));
  }

  @Test
  void aSegmentThatEndsWhereItStartsHasNotReachedItsFinishYet() {
    var loop = run(ModuleStart.FORWARD).motion().timings().get(3);
    assertThat(loop.finishReachedSeconds()).isGreaterThan(1.0);
  }

  @Test
  void aTurnInPlaceHasReferenceSamplesOverTime() {
    var spin = of("spin", run(ModuleStart.FORWARD).motion().reference());
    var first = spin.get(0);
    var last = spin.get(spin.size() - 1);
    assertThat(last.timestampSeconds() - first.timestampSeconds()).isGreaterThan(0.3);
    assertThat(Math.abs(last.headingRadians() - first.headingRadians())).isGreaterThan(1.5);
    for (int i = 1; i < spin.size(); i++) {
      assertThat(spin.get(i).timestampSeconds())
          .isGreaterThanOrEqualTo(spin.get(i - 1).timestampSeconds());
    }
  }

  @Test
  void customWheelAnglesAreNotAGuess() {
    var custom =
        new ModuleStart("CUSTOM", ImmutableList.of(1.0, 1.0, 1.0, 1.0), ImmutableList.of());
    assertThat(run(custom).motion().wheelsAssumed()).isFalse();
  }

  @Test
  void expectedMotionMatchesARobotThatBehavesAsExpected() {
    for (var wheels : ImmutableList.of("FORWARD", "SIDEWAYS", "X")) {
      var result = run(preset(wheels));
      var motion = result.motion();
      assertThat(motion).isNotNull();
      assertThat(motion.wheelStart()).isEqualTo(wheels);
      assertThat(motion.wheelsAssumed()).isTrue();
      assertThat(motion.timings()).hasSize(4);
      int i = 0;
      for (var sample : result.trajectory()) {
        while (motion.expected().get(i).timestampSeconds() < sample.timestampSeconds() - 1e-6
            || !motion.expected().get(i).segmentId().equals(sample.segmentId())) {
          i++;
        }
        var expected = motion.expected().get(i);
        assertThat(Math.hypot(expected.x() - sample.x(), expected.y() - sample.y()))
            .as("%s wheels at %s s", wheels, sample.timestampSeconds())
            .isLessThan(0.03);
      }
      for (var timing : motion.timings()) {
        assertThat(timing.completedSeconds()).isNotNull();
        assertThat(timing.completedSeconds()).isCloseTo(timing.expectedSeconds(), within(0.061));
        assertThat(timing.plannedSeconds()).isLessThan(timing.completedSeconds() + 0.021);
        assertThat(timing.firstCommandSeconds()).isEqualTo(0.0);
      }
    }
  }

  @Test
  void showsTheSpeedAMovingFinishAsksForNextToTheSpeedItGets() {
    var timings = run(ModuleStart.FORWARD).motion().timings();
    var out = timings.get(0);
    assertThat(out.requestedEndSpeed()).isEqualTo(1.5);
    assertThat(out.expectedEndSpeed()).isCloseTo(1.5, within(0.3));
    assertThat(out.endSpeed()).isCloseTo(out.expectedEndSpeed(), within(0.1));
    assertThat(timings.get(1).requestedEndSpeed()).isEqualTo(0);
    // A stop first passes the finish, then settles.
    assertThat(timings.get(1).finishReachedSeconds()).isLessThan(timings.get(1).completedSeconds());
  }
}
