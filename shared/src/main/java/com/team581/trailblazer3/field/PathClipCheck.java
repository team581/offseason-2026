package com.team581.trailblazer3.field;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Comparator.comparingDouble;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import java.util.ArrayList;
import java.util.List;

/**
 * Finds where the robot's bumpers touch a field obstacle along a planned path. Planning never reads
 * obstacles; this is how an author finds out a path needs changing.
 */
public final class PathClipCheck {
  /** Why a clip happens, and so what kind of edit fixes it. */
  public enum Cause {
    /** The bumpers clear at that position at the heading before or after the turn. */
    TURN,
    /** They don't: the path itself has to move. */
    PATH
  }

  /**
   * One continuous stretch of contact with one obstacle.
   *
   * @param obstacle keepout index, or {@link #FIELD_WALL}
   * @param obstacleId such as {@code blue-climb-tower}
   * @param firstContact the first planned pose in contact
   * @param deepest the planned pose with the most overlap
   * @param depthMeters overlap at {@code deepest}
   * @param startProgress path progress at first contact
   * @param endProgress path progress at last contact
   * @param goalIndex the goal at the end of the leg the clip starts on
   * @param cause whether moving the turn could fix it
   */
  public record Clip(
      int obstacle,
      String obstacleId,
      Pose2d firstContact,
      Pose2d deepest,
      double depthMeters,
      double startProgress,
      double endProgress,
      int goalIndex,
      Cause cause) {
    /** {@code blue climb tower} for {@code blue-climb-tower}. */
    public String obstacleLabel() {
      return obstacleId.replace('-', ' ');
    }
  }

  /**
   * Planned poses along a path, in order of progress. A turn in place repeats the same progress.
   */
  public static final class PlannedPoses {
    private final double[] progress;
    private final double[] x;
    private final double[] y;
    private final double[] heading;
    private final double[] anchors;

    /**
     * @param anchors each goal's progress along the path
     */
    public PlannedPoses(
        double[] progress, double[] x, double[] y, double[] heading, double[] anchors) {
      checkArgument(
          progress.length == x.length && x.length == y.length && y.length == heading.length,
          "Planned pose arrays must line up");
      this.progress = progress.clone();
      this.x = x.clone();
      this.y = y.clone();
      this.heading = heading.clone();
      this.anchors = anchors.clone();
    }

    public double heading(int i) {
      return heading[i];
    }

    public Pose2d pose(int i) {
      return new Pose2d(x[i], y[i], Rotation2d.fromRadians(heading[i]));
    }

    public double progress(int i) {
      return progress[i];
    }

    public int size() {
      return progress.length;
    }
  }

  /** Obstacle index used for the field perimeter. */
  public static final int FIELD_WALL = -1;

  /** Largest progress step between samples, in meters. */
  public static final double PROGRESS_STEP_METERS = 0.025;

  /** Largest heading step between samples. */
  public static final double HEADING_STEP_RADIANS = Math.toRadians(5.0);

  private static final double TURNING_RADIANS = 1e-4;

  /** Every clip along {@code poses}, ordered by where contact starts. */
  public static List<Clip> check(PlannedPoses poses, FieldClearance field) {
    int obstacles = field.keepouts().size();
    var clips = new ArrayList<Clip>();
    for (int k = FIELD_WALL; k < obstacles; k++) {
      int start = -1;
      int deepest = -1;
      double depth = 0;
      for (int i = 0; i <= poses.size(); i++) {
        double clearance = i < poses.size() ? obstacleClearance(field, k, poses, i) : 1;
        if (clearance < 0) {
          if (start < 0) {
            start = i;
            deepest = i;
            depth = -clearance;
          } else if (-clearance > depth) {
            deepest = i;
            depth = -clearance;
          }
        } else if (start >= 0) {
          clips.add(clip(poses, field, k, start, i - 1, deepest, depth));
          start = -1;
        }
      }
    }
    clips.sort(comparingDouble(Clip::startProgress));
    return List.copyOf(clips);
  }

  /**
   * TURN if, at the deepest pose's position, the bumpers clear everything at the heading the turn
   * started from or the heading it ends at. PATH otherwise, or when the robot isn't turning there.
   */
  private static Cause cause(PlannedPoses poses, FieldClearance field, int deepest) {
    double[] heading = poses.heading;
    int n = poses.size();
    boolean turningBefore = deepest > 0 && turning(heading, deepest - 1);
    boolean turningAfter = deepest < n - 1 && turning(heading, deepest);
    if (!turningBefore && !turningAfter) {
      return Cause.PATH;
    }
    int from = deepest;
    while (from > 0 && turning(heading, from - 1)) {
      from--;
    }
    int to = deepest;
    while (to < n - 1 && turning(heading, to)) {
      to++;
    }
    double x = poses.x[deepest];
    double y = poses.y[deepest];
    for (double angle : new double[] {heading[from], heading[to]}) {
      if (field.clearance(x, y, Math.cos(angle), Math.sin(angle)) >= 0) {
        return Cause.TURN;
      }
    }
    return Cause.PATH;
  }

  private static Clip clip(
      PlannedPoses poses,
      FieldClearance field,
      int obstacle,
      int first,
      int last,
      int deepest,
      double depth) {
    double startProgress = poses.progress[first];
    double[] anchors = poses.anchors;
    int goal = Math.max(0, anchors.length - 1);
    for (int g = 0; g < anchors.length; g++) {
      if (anchors[g] >= startProgress - 1e-9) {
        goal = g;
        break;
      }
    }
    return new Clip(
        obstacle,
        obstacle == FIELD_WALL ? "field-wall" : field.name(obstacle),
        poses.pose(first),
        poses.pose(deepest),
        depth,
        startProgress,
        poses.progress[last],
        goal,
        cause(poses, field, deepest));
  }

  private static double obstacleClearance(
      FieldClearance field, int obstacle, PlannedPoses poses, int i) {
    double cos = Math.cos(poses.heading[i]);
    double sin = Math.sin(poses.heading[i]);
    return obstacle == FIELD_WALL
        ? field.wallClearance(poses.x[i], poses.y[i], cos, sin)
        : field.keepoutClearance(obstacle, poses.x[i], poses.y[i], cos, sin);
  }

  private static boolean turning(double[] heading, int i) {
    return Math.abs(MathUtil.angleModulus(heading[i + 1] - heading[i])) > TURNING_RADIANS;
  }

  private PathClipCheck() {}
}
