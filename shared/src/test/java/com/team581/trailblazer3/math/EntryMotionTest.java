package com.team581.trailblazer3.math;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.List;
import org.junit.jupiter.api.Test;

final class EntryMotionTest {
  private static final double DT = 0.02;
  private static final Pose2d START = new Pose2d(0, 1, Rotation2d.kZero);
  private static final Translation2d FIRST = new Translation2d(3, 0);
  private static final AutoSegment SEGMENT =
      Trailblazer.segment("entry")
          .point(new Pose2d(FIRST, Rotation2d.kZero))
          .within(0.25)
          .point(new Pose2d(4, 0, Rotation2d.kZero))
          .build();
  private static final List<TrailblazerConfig> ROBOTS =
      ImmutableList.of(
          TrailblazerConfig.COMP_BOT,
          TrailblazerConfig.OFFSEASON_BOT,
          TrailblazerConfig.NEW_MEMBER_BOT);

  /** Where a robot at {@code x, y} moving straight ahead joins a path past two points to a stop. */
  private static List<Goal> joined(AutoSegment segment, double x, double y) {
    var limits = DrivetrainLimits.derive(TrailblazerConfig.COMP_BOT, DT, segment.limits());
    return EntryMotion.plan(
            new Pose2d(x, y, Rotation2d.kZero),
            new ChassisSpeeds(2.0, 0, 0),
            segment.goals(),
            limits,
            limits.forTurningAround(Double.POSITIVE_INFINITY, 2.0),
            DT)
        .goals();
  }

  private static int loops(EntryMotion entry) {
    int loops = 0;
    while (!entry.finished() && loops < 200) {
      entry.advance(DT);
      loops++;
    }
    return loops;
  }

  private static EntryMotion plan(TrailblazerConfig config, Translation2d velocity) {
    var limits = DrivetrainLimits.derive(config, DT, SEGMENT.limits());
    return EntryMotion.plan(
        START,
        new ChassisSpeeds(velocity.getX(), velocity.getY(), 0),
        SEGMENT.goals(),
        limits,
        limits.forTurningAround(Double.POSITIVE_INFINITY, velocity.getNorm()),
        DT);
  }

  /** {@code speed} at {@code degrees} from straight at the first point. */
  private static Translation2d velocity(double speed, double degrees) {
    return new Translation2d(
        speed,
        FIRST.minus(START.getTranslation()).getAngle().plus(Rotation2d.fromDegrees(degrees)));
  }

  @Test
  void doesNotGoBackToAPointItIsAlreadyCloseEnoughTo() {
    var segment =
        Trailblazer.segment("in-line")
            .point(new Translation2d(3, 0))
            .within(0.45)
            .point(new Translation2d(3.5, 0))
            .within(0.2)
            .point(new Pose2d(4, 0, Rotation2d.kZero))
            .build();
    // Just past the first point, and close enough to it: joins the line to the next point
    var past = joined(segment, 3.1, 0.05);
    assertThat(past).hasSize(3);
    assertThat(past.get(0).pose().getX()).isEqualTo(3.25);
    assertThat(past.subList(1, 3)).containsExactlyElementsOf(segment.goals().subList(1, 3));

    // Past both points: the first one is where the path starts
    var pastBoth = joined(segment, 3.4, 0.05);
    assertThat(pastBoth).hasSize(3);
    assertThat(pastBoth.get(0).pose().getX()).isBetween(3.4, 3.7);
    assertThat(pastBoth.get(1).pose().getX()).isEqualTo(3.75);
    assertThat(pastBoth.get(2)).isEqualTo(segment.goals().get(2));

    // Not close enough to the first point yet: has to pass it
    assertThat(joined(segment, 3.1, 0.5)).containsExactlyElementsOf(segment.goals());
    assertThat(joined(segment, 1.0, 0.0)).containsExactlyElementsOf(segment.goals());
  }

  @Test
  void doesNotStopForAFirstPointItIsAlreadyNearlyDrivingAt() {
    // 1 m away at full speed there is no room to aim at the point, so the path steers it back.
    var close = new Pose2d(FIRST.getX() - 1, 0, Rotation2d.kZero);
    var speeds = new ChassisSpeeds(3.0 * Math.cos(0.5), 3.0 * Math.sin(0.5), 0);
    for (var config : ROBOTS) {
      var limits = DrivetrainLimits.derive(config, DT, SEGMENT.limits());
      var entry =
          EntryMotion.plan(
              close,
              speeds,
              SEGMENT.goals(),
              limits,
              limits.forTurningAround(Double.POSITIVE_INFINITY, 3),
              DT);
      assertThat(entry.finished()).isTrue();
      assertThat(entry.pathStart().getTranslation()).isEqualTo(close.getTranslation());
      assertThat(entry.drift()).isBetween(0.05, 0.25);
    }
  }

  @Test
  void endsDrivingAtTheFirstPointFromEveryDirection() {
    for (var config : ROBOTS) {
      for (double speed : new double[] {0.5, 1.5, 3}) {
        for (int degrees = 0; degrees < 360; degrees += 10) {
          var entry = plan(config, velocity(speed, degrees));
          assertThat(loops(entry)).as("%s m/s at %s", speed, degrees).isLessThan(100);
          var left = FIRST.minus(entry.pathStart().getTranslation());
          double end = entry.velocity().getNorm();
          if (end > 0) {
            double missed = Math.abs(left.cross(entry.velocity().div(end)));
            assertThat(missed).as("%s m/s at %s", speed, degrees).isLessThan(0.03);
            assertThat(left.dot(entry.velocity())).isPositive();
          }
        }
      }
    }
  }

  @Test
  void goesStraightBackInOnePush() {
    var entry = plan(TrailblazerConfig.COMP_BOT, velocity(3, 180));
    // 3 m/s to rest at 97% of 8.5 m/s^2 is 0.37 s; it goes on through zero from there.
    for (int i = 0; i < 25; i++) {
      entry.advance(DT);
    }
    assertThat(entry.velocity().dot(FIRST.minus(START.getTranslation()))).isPositive();
  }

  @Test
  void hasNothingToDoFromRestOrWhenAlreadyDrivingAtTheFirstPoint() {
    for (double speed : new double[] {0, 2}) {
      var entry = plan(TrailblazerConfig.COMP_BOT, velocity(speed, 0));
      assertThat(entry.pathStart().getTranslation().getDistance(START.getTranslation()))
          .isLessThan(0.05);
      // Straight at the first point the whole way.
      assertThat(
              Math.abs(
                  FIRST
                      .minus(START.getTranslation())
                      .cross(entry.pathStart().getTranslation().minus(START.getTranslation()))))
          .isLessThan(1e-6);
    }
  }

  @Test
  void neverAsksForMoreThanTheTraction() {
    for (var config : ROBOTS) {
      for (int degrees = 0; degrees < 360; degrees += 10) {
        var velocity = velocity(3, degrees);
        var entry = plan(config, velocity);
        for (int i = 0; i < 60; i++) {
          entry.advance(DT);
          assertThat(entry.velocity().getDistance(velocity) / DT)
              .isLessThanOrEqualTo(config.carpet().frictionLimit());
          velocity = entry.velocity();
        }
      }
    }
  }

  /** Switching segments partway, the robot is often right beside the first point. */
  @Test
  void neverCrawlsWhenStartingBesideTheFirstPoint() {
    var segment =
        Trailblazer.segment("beside")
            .point(new Translation2d(3, 0))
            .within(0.45)
            .point(new Translation2d(3.5, 0))
            .within(0.55)
            .point(new Pose2d(3.9, 0, Rotation2d.kZero))
            .build();
    for (double x = 2.7; x <= 3.4; x += 0.1) {
      for (double y = -0.3; y <= 0.31; y += 0.1) {
        for (double vx = 0; vx <= 2.5; vx += 0.5) {
          var follower = new Follower(TrailblazerConfig.COMP_BOT, DT);
          var pose = new Pose2d(x, y, Rotation2d.kZero);
          var speeds = new ChassisSpeeds(vx, 0, 0);
          var plan = follower.plan(follower.enter(segment, pose, speeds));
          boolean following = false;
          int loops = 0;
          while (!follower.atGoal() && loops < 200) {
            if (!following && follower.canJoin(plan, pose)) {
              follower.activate(plan);
              following = true;
            }
            speeds = follower.update(loops * DT, pose, speeds).commandedFieldSpeeds();
            pose =
                new Pose2d(
                    pose.getX() + speeds.vxMetersPerSecond * DT,
                    pose.getY() + speeds.vyMetersPerSecond * DT,
                    pose.getRotation());
            loops++;
          }
          assertThat(loops * DT).as("(%.1f, %.1f) at %.1f m/s", x, y, vx).isLessThan(1.6);
        }
      }
    }
  }

  @Test
  void turnsAroundWithoutStoppingUnlessItGoesStraightBack() {
    for (double degrees : new double[] {60, 90, 120, 135, -90, -135}) {
      var entry = plan(TrailblazerConfig.COMP_BOT, velocity(3, degrees));
      double slowest = 3;
      while (!entry.finished()) {
        entry.advance(DT);
        slowest = Math.min(slowest, entry.velocity().getNorm());
      }
      assertThat(slowest).as("%s degrees", degrees).isGreaterThan(0.6);
    }
  }

  @Test
  void waitsShortOfTheFirstPointWhenThePathNeverComes() {
    var entry = plan(TrailblazerConfig.COMP_BOT, velocity(3, 120));
    for (int i = 0; i < 300; i++) {
      entry.advance(DT);
    }
    assertThat(entry.velocity().getNorm()).isLessThan(0.05);
    assertThat(entry.position().getDistance(FIRST)).isBetween(0.2, 0.4);
  }
}
