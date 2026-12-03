package com.team581.trailblazer3;

import edu.wpi.first.math.geometry.Pose2d;

/**
 * An auto align path placed at one target, made by {@code Trailblazer.segment(...).alignAt(...)}.
 * If the path has a {@code waitAt} point, it is split there so the robot can wait for its
 * mechanism; otherwise all three segments are the same.
 *
 * @param name the target's name
 * @param target where the target is (Blue side)
 * @param direct every point except the wait point, for when the mechanism is already ready
 * @param toWait the points up to the wait point
 * @param fromWait the points after the wait point
 */
public record AlignPath(
    String name, Pose2d target, AutoSegment direct, AutoSegment toWait, AutoSegment fromWait) {
  /** Whether the path has a wait point. */
  public boolean waits() {
    return !toWait.equals(direct);
  }

  /** The last point (Blue side). */
  public Pose2d finalPose() {
    return direct.endPose();
  }

  /** The wait point, or the last point if there is none (Blue side). */
  public Pose2d waitPose() {
    return toWait.endPose();
  }
}
