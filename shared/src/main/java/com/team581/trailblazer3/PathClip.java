package com.team581.trailblazer3;

import com.team581.trailblazer3.field.PathClipCheck;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.Locale;

/**
 * Where a planned auto path makes the bumpers touch a field obstacle, told the way the auto is
 * written: on the Blue side.
 *
 * @param segmentId the segment's id
 * @param obstacleLabel the obstacle on the Blue side, such as {@code blue climb tower}
 * @param bluePoint first contact, Blue side
 * @param clip the clip as planned, on the alliance it was planned for
 */
public record PathClip(
    String segmentId, String obstacleLabel, Translation2d bluePoint, PathClipCheck.Clip clip) {
  /** {@code Path trench-rotation hits blue climb tower at (4.12, 1.37)}. */
  public String faultMessage() {
    return String.format(
        Locale.ROOT,
        "Path %s hits %s at (%.2f, %.2f)",
        segmentId,
        obstacleLabel,
        bluePoint.getX(),
        bluePoint.getY());
  }
}
