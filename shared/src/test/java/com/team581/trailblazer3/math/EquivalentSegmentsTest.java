package com.team581.trailblazer3.math;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableMap;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.List;
import java.util.Map;
import org.junit.jupiter.api.Test;

/**
 * The same drive must get the same commands however it is written: an auto's strafe out of the
 * trench and an auto align with the same start, end, and turn are the same task.
 */
final class EquivalentSegmentsTest {
  private record Drive(List<ChassisSpeeds> commands, List<Pose2d> poses) {}

  private static final double DT = 0.020;
  private static final Pose2d START = new Pose2d(3.0, 1.0, Rotation2d.k180deg);

  private static void assertSameCommands(Map<String, AutoSegment> spellings) {
    var expected = drive(spellings.values().iterator().next()).commands();
    spellings.forEach((name, segment) -> {
      var commands = drive(segment).commands();
      assertThat(commands).as(name).hasSameSizeAs(expected);
      for (int i = 0; i < expected.size(); i++) {
        var difference = commands.get(i).minus(expected.get(i));
        assertThat(
                Math.hypot(difference.vxMetersPerSecond, difference.vyMetersPerSecond)
                    + Math.abs(difference.omegaRadiansPerSecond))
            .as("%s, loop %d", name, i)
            .isLessThan(1e-6);
      }
    });
  }

  private static Drive drive(AutoSegment segment) {
    var follower = new Follower(TrailblazerConfig.COMP_BOT, DT);
    follower.activate(follower.plan(segment, START));
    var pose = START;
    var speeds = new ChassisSpeeds();
    var commands = new ArrayList<ChassisSpeeds>();
    var poses = new ArrayList<Pose2d>();
    for (int i = 0; i < 300 && !follower.atGoal(); i++) {
      var command = follower.update(i * DT, pose, speeds).commandedFieldSpeeds();
      commands.add(command);
      poses.add(pose);
      double response = DT / (TrailblazerConfig.COMP_BOT.carpet().driveResponseLagSeconds() + DT);
      speeds = speeds.plus(command.minus(speeds).times(response));
      pose =
          new Pose2d(
              pose.getX() + speeds.vxMetersPerSecond * DT,
              pose.getY() + speeds.vyMetersPerSecond * DT,
              pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * DT)));
    }
    assertThat(follower.atGoal()).isTrue();
    return new Drive(commands, poses);
  }

  private static AutoSegment.Builder segment() {
    return Trailblazer.segment("equivalent");
  }

  /** Every way to write a 3 m strafe that turns by {@code turnDegrees}. */
  private static Map<String, AutoSegment> spellings(double turnDegrees, boolean direction) {
    var end = new Pose2d(3.0, 4.0, START.getRotation().plus(Rotation2d.fromDegrees(turnDegrees)));
    var absolute = segment().point(end);
    var numbers = segment().point(3.0, 4.0, end.getRotation().getDegrees());
    var relative = segment().relativeTo(end).point(0, 0, 0);
    var turnedFrame =
        segment()
            .relativeTo(new Pose2d(3.0, 5.0, Rotation2d.fromDegrees(90)))
            .point(-1, 0, end.getRotation().getDegrees() - 90);
    var spellings = ImmutableMap.<String, AutoSegment>builder();
    if (!direction) {
      spellings.put("pose only", absolute.build());
      spellings.put("numbers", numbers.build());
      spellings.put("relative to the end", relative.build());
      spellings.put("relative to a turned frame", turnedFrame.build());
    }
    spellings.put("pose, with a direction", turning(absolute, turnDegrees));
    spellings.put("numbers, with a direction", turning(numbers, turnDegrees));
    spellings.put("relative, with a direction", turning(relative, turnDegrees));
    spellings.put("turned frame, with a direction", turning(turnedFrame, turnDegrees));
    return spellings.buildOrThrow();
  }

  private static AutoSegment turning(AutoSegment.Builder builder, double turnDegrees) {
    return (turnDegrees > 0 ? builder.counterClockwise() : builder.clockwise()).build();
  }

  @Test
  void aHalfTurnIsTheSameInEveryFrameOnceItsDirectionIsSet() {
    assertSameCommands(spellings(180, true));
  }

  @Test
  void aShortestTurnIsTheSameWithOrWithoutItsDirection() {
    assertSameCommands(spellings(170, false));
    assertSameCommands(spellings(-60, false));
  }

  /** The robot turns along the strafe as planned, instead of spinning first or finishing after. */
  @Test
  void thePostTrenchTurnFollowsItsPlan() {
    var segment = spellings(180, true).values().iterator().next();
    var heading = new Follower(TrailblazerConfig.COMP_BOT, DT).plan(segment, START).heading();
    for (var pose : drive(segment).poses()) {
      double along = pose.getY() - START.getY();
      double planned = heading.sample(along).angle();
      double error = MathUtil.angleModulus(pose.getRotation().getRadians() - planned);
      assertThat(Math.abs(error)).as("at %.2f m", along).isLessThan(Math.toRadians(8));
    }
    assertThat(heading.sample(1.5).angle() - heading.sample(0).angle())
        .isBetween(Math.toRadians(80), Math.toRadians(130));
  }
}
