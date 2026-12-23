package com.team581.trailblazer3.math;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.preview.PreviewRunner;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.ValueSource;

final class JointReferenceTest {
  private static final DrivetrainLimits LIMITS =
      DrivetrainLimits.derive(PreviewRunner.robotProfile("581").config(), 0.02);
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.kZero);

  private static AutoSegment drive(double distance, double heading) {
    return Trailblazer.segment("drive").point(2 + distance, 2, heading).build();
  }

  @ParameterizedTest
  @ValueSource(doubles = {0.001, 0.008, 0.02, 0.05, 0.1})
  void aTurnOverAFewMillimetersTakesAboutAsLongAsATurnInPlace(double distance) {
    var follower = new Follower(PreviewRunner.robotProfile("581").config(), 0.02);
    double inPlace = follower.plan(drive(0, 120), START).reference().seconds();
    double nearly = follower.plan(drive(distance, 120), START).reference().seconds();
    assertThat(nearly).isBetween(inPlace, inPlace + 0.15);
  }

  @Test
  void isNeverSlowerThanTheScheduleItStartsFrom() {
    var segments =
        ImmutableList.of(
            drive(3, 0),
            drive(3, 170),
            drive(0.6, 90),
            Trailblazer.segment("corner").point(4, 2).within(0.4).point(4, 5, -120).build(),
            Trailblazer.segment("moving").point(3, 3, 45).point(6, 3, 180).endSpeed(2).build());
    for (var segment : segments) {
      var goals = segment.goals();
      var path = PathBuilder.build(START.getTranslation(), goals, LIMITS.braking());
      var baseline = HeadingSchedule.build(path, goals, 0);
      var workspace = new VelocityProfiler.Workspace();
      double before = JointReference.time(path, goals, baseline, LIMITS, workspace).seconds();
      double after = JointReference.fastest(path, goals, baseline, LIMITS).reference().seconds();
      assertThat(after).as(segment.id()).isLessThanOrEqualTo(before + 0.002);
    }
  }
}
