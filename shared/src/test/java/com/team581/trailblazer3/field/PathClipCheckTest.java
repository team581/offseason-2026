package com.team581.trailblazer3.field;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.field.FieldGeometry.Symmetry;
import com.team581.trailblazer3.field.PathClipCheck.Cause;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.PathBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.List;
import org.junit.jupiter.api.Test;

final class PathClipCheckTest {
  private static final FieldGeometry FIELD = new FieldGeometry(16.5, 8.2, Symmetry.ROTATIONAL_180);

  private static final List<Translation2d> BOX =
      ImmutableList.of(
          new Translation2d(4.0, 2.0),
          new Translation2d(5.0, 2.0),
          new Translation2d(5.0, 3.0),
          new Translation2d(4.0, 3.0));

  private static List<PathClipCheck.Clip> clips(
      com.team581.trailblazer3.AutoSegment segment, Pose2d start, FieldClearance field) {
    return new Follower(TrailblazerConfig.COMP_BOT, 0.02).plan(segment, start).clips(field);
  }

  private static Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void cleanPathHasNoClips() {
    var field =
        new FieldClearance(FIELD, 0.4, 0.4, 0.04, ImmutableList.of(BOX), ImmutableList.of("box"));
    var segment = Trailblazer.segment("clean").stopAt(8.0, 5.0, 0).build();
    assertThat(clips(segment, pose(2, 5, 0), field)).isEmpty();
  }

  @Test
  void cornerFilletIsNotShrunkForAnObstacle() {
    var keepout =
        ImmutableList.of(
            new Translation2d(2.0, 0.0),
            new Translation2d(4.0, 0.0),
            new Translation2d(4.0, 1.2),
            new Translation2d(2.0, 1.2));
    var field = new FieldGeometry(12.0, 7.0, Symmetry.ROTATIONAL_180);
    var clearance =
        new FieldClearance(
            field, 0.30, 0.30, 0.05, ImmutableList.of(keepout), ImmutableList.of("block"));
    var segment =
        Trailblazer.segment("corner")
            .through(3.0, 1.8)
            .within(1.5)
            .face(0.0)
            .stopAt(6.0, 0.0, 0.0)
            .build();
    var built = PathBuilder.build(Translation2d.kZero, segment.goals(), 3.0);
    assertThat(built.warnings()).isEmpty();

    var found = clips(segment, new Pose2d(), clearance);
    assertThat(found).extracting(PathClipCheck.Clip::obstacleId).contains("block");
  }

  @Test
  void finishThroughOverrunIntoAWallIsChecked() {
    var field = new FieldClearance(FIELD, 0.4, 0.4, 0.04, ImmutableList.of());
    var segment = Trailblazer.segment("overrun").finishThrough(pose(15.4, 4, 0), 3.0).build();
    var found = clips(segment, pose(10, 4, 0), field);
    assertThat(found).hasSize(1);
    assertEquals(PathClipCheck.FIELD_WALL, found.get(0).obstacle());
    assertThat(found.get(0).startProgress()).isGreaterThan(5.4);
  }

  @Test
  void flippedFieldNamesKeepoutsByWhereTheyAre() {
    var blue = Field2026.clearance(0.4);
    var red = blue.forAlliance(Alliance.Red);
    assertEquals("blue-right-barrier", blue.name(0));
    assertEquals("red-right-barrier", red.name(0));
    assertEquals("blue-climb-tower", red.name(7));
    assertEquals(blue.keepouts().get(4).size(), red.keepouts().get(0).size());
  }

  @Test
  void headingNeverJumpsMoreThanTheStepBetweenSamples() {
    var segment =
        Trailblazer.segment("quick-turn").through(2.2, 1.0).face(90).stopAt(pose(4, 1, 90)).build();
    var poses =
        new Follower(TrailblazerConfig.COMP_BOT, 0.02).plan(segment, pose(2, 1, 0)).plannedPoses();
    for (int i = 1; i < poses.size(); i++) {
      double jump =
          Math.abs(
              edu.wpi.first.math.MathUtil.angleModulus(poses.heading(i) - poses.heading(i - 1)));
      assertThat(jump).isLessThanOrEqualTo(PathClipCheck.HEADING_STEP_RADIANS + 1e-9);
      assertThat(poses.progress(i) - poses.progress(i - 1))
          .isLessThanOrEqualTo(PathClipCheck.PROGRESS_STEP_METERS + 1e-9);
    }
  }

  @Test
  void straightPathThroughAnObstacleIsOnePathClip() {
    var field =
        new FieldClearance(FIELD, 0.4, 0.4, 0.04, ImmutableList.of(BOX), ImmutableList.of("box"));
    var segment = Trailblazer.segment("through-box").stopAt(8.0, 2.5, 0).build();
    var found = clips(segment, pose(2, 2.5, 0), field);

    assertThat(found).hasSize(1);
    var clip = found.get(0);
    assertEquals("box", clip.obstacleId());
    assertEquals(Cause.PATH, clip.cause());
    assertEquals(0, clip.goalIndex());
    // The bumper front (0.4 m ahead of center) reaches x = 4 when the center is at 3.6.
    assertEquals(3.6, clip.firstContact().getX(), PathClipCheck.PROGRESS_STEP_METERS);
    assertEquals(1.6, clip.startProgress(), PathClipCheck.PROGRESS_STEP_METERS);
    // Last contact: the bumper back leaves x = 5 when the center is at 5.4.
    assertEquals(3.4, clip.endProgress(), PathClipCheck.PROGRESS_STEP_METERS);
    // Centered in the 1 m box, the bumpers overlap it by 0.5 + 0.4 m.
    assertEquals(0.9, clip.depthMeters(), 0.03);
  }

  @Test
  void turningNextToAWallIsATurnClip() {
    // Half-size 0.4 m clears the wall 0.5 m away facing along it, but a corner reaches 0.57 m.
    var field = new FieldClearance(FIELD, 0.4, 0.4, 0.04, ImmutableList.of());
    var segment =
        Trailblazer.segment("turn-by-wall").stopAt(pose(5, 0.5, 0)).counterClockwise().build();
    var found = clips(segment, pose(2, 0.5, 180), field);

    assertThat(found).isNotEmpty();
    for (var clip : found) {
      assertEquals(PathClipCheck.FIELD_WALL, clip.obstacle());
      assertEquals("field wall", clip.obstacleLabel());
      assertEquals(Cause.TURN, clip.cause());
    }
  }

  @Test
  void turnIsSpreadOverThePathWhateverIsNearby() {
    var segment =
        Trailblazer.segment("turn-by-wall").stopAt(pose(5, 0.5, 0)).counterClockwise().build();
    var poses =
        new Follower(TrailblazerConfig.COMP_BOT, 0.02)
            .plan(segment, pose(2, 0.5, 180))
            .plannedPoses();
    // Halfway along, the robot is halfway through the turn: nothing holds the turn back.
    double halfway = Double.NaN;
    for (int i = 0; i < poses.size(); i++) {
      if (poses.progress(i) >= 1.5) {
        halfway = Math.toDegrees(poses.heading(i));
        break;
      }
    }
    assertEquals(270, halfway, 25);
  }
}
