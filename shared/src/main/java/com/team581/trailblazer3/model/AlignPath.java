package com.team581.trailblazer3.model;

import static com.google.common.base.Preconditions.checkArgument;

import edu.wpi.first.math.geometry.Pose2d;
import java.util.List;
import java.util.function.UnaryOperator;
import java.util.stream.IntStream;

/**
 * The points a teleop align drives, in order, written with the usual segment builder so each point
 * keeps its own tolerance. A stop before the last point is the wait point: the robot holds there
 * until its mechanism is ready, and skips it when the mechanism is already ready.
 *
 * @param direct every point except the wait point
 * @param toWait the points up to and stopping at the wait point ({@code direct} if there is none)
 * @param fromWait the points after the wait point ({@code direct} if there is none)
 */
public record AlignPath(AutoSegment direct, AutoSegment toWait, AutoSegment fromWait) {
  /**
   * Builds an align path from {@code points}, for example {@code p -> p.through(...).stopAt(...)}.
   */
  public static AlignPath of(String id, UnaryOperator<AutoSegment.Builder> points) {
    var builder = points.apply(new AutoSegment.Builder(id));
    var goals = builder.goals();
    var all = IntStream.range(0, goals.size()).boxed().toList();
    var waits =
        all.stream()
            .filter(i -> i < goals.size() - 1 && goals.get(i).passType() == Goal.PassType.STOP)
            .toList();
    checkArgument(waits.size() <= 1, "Align path %s has more than one wait stop", id);
    if (waits.isEmpty()) {
      var direct = builder.build(id, all);
      return new AlignPath(direct, direct, direct);
    }
    int wait = waits.get(0);
    return new AlignPath(
        builder.build(id, all.stream().filter(i -> i != wait).toList()),
        builder.build(id + "-to-wait", all.subList(0, wait + 1)),
        builder.build(id + "-from-wait", all.subList(wait + 1, all.size())));
  }

  private static Pose2d endPose(AutoSegment segment) {
    List<Goal> goals = segment.goals();
    return goals.get(goals.size() - 1).pose();
  }

  /** Whether the path has a wait point. */
  public boolean waits() {
    return !toWait.equals(direct);
  }

  /** The last point, in the authored (Blue) frame. */
  public Pose2d finalPose() {
    return endPose(direct);
  }

  /** The wait point ({@link #finalPose()} if there is none), in the authored (Blue) frame. */
  public Pose2d waitPose() {
    return endPose(toWait);
  }
}
