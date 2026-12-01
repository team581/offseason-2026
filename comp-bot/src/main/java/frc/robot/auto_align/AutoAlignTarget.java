package frc.robot.auto_align;

import static frc.robot.config.CompAutoField.HUB_FRONT_SHOT;
import static frc.robot.config.CompAutoField.RIGHT_CLIMB_POSE;
import static frc.robot.config.CompAutoField.RIGHT_TRENCH_START;
import static frc.robot.config.CompAutoField.offset;

import com.team581.trailblazer3.model.AlignPath;
import com.team581.trailblazer3.model.AutoSegment;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import java.util.Locale;
import java.util.function.UnaryOperator;

/**
 * Auto align targets, authored on the Blue side and mirrored for Red.
 *
 * <p>Each target lists the points the robot drives, in order, each with its own tolerance: {@code
 * through(pose, blendMeters)} passes near a point, {@code stopAt(pose)} settles at one. A stop
 * before the last point is where the robot waits for the hood; if the hood is already ready, it is
 * skipped.
 */
public enum AutoAlignTarget {
  HUB_FRONT(p ->
      p.through(offset(HUB_FRONT_SHOT, -1.0, 0.0), 0.25)
          .stopAt(offset(HUB_FRONT_SHOT, -0.127, 0.0))
          .stopAt(HUB_FRONT_SHOT)),
  RIGHT_TRENCH(p ->
      p.through(offset(RIGHT_TRENCH_START, -1.25, 0.0), 0.25)
          .stopAt(offset(RIGHT_TRENCH_START, -0.127, 0.0))
          .stopAt(RIGHT_TRENCH_START)),
  RIGHT_CLIMB_TOWER(p ->
      p.through(offset(RIGHT_CLIMB_POSE, 1.0, 0.0), 0.25)
          .stopAt(offset(RIGHT_CLIMB_POSE, 0.127, 0.0))
          .stopAt(RIGHT_CLIMB_POSE));

  /** Returns the target whose final pose is closest to {@code robotPose}. */
  public static AutoAlignTarget closest(Pose2d robotPose, Alliance alliance) {
    var best = HUB_FRONT;
    for (var target : values()) {
      if (distance(robotPose, target, alliance) < distance(robotPose, best, alliance)) {
        best = target;
      }
    }
    return best;
  }

  private static double distance(Pose2d robotPose, AutoAlignTarget target, Alliance alliance) {
    return robotPose.getTranslation().getDistance(target.finalPose(alliance).getTranslation());
  }

  final AlignPath path;

  AutoAlignTarget(UnaryOperator<AutoSegment.Builder> points) {
    path = AlignPath.of("auto-align-" + name().toLowerCase(Locale.ROOT), points);
  }

  public Pose2d finalPose(Alliance alliance) {
    return CompAutoField.pose(path.finalPose(), alliance);
  }

  /** Where the robot waits for the hood ({@link #finalPose} if it never waits). */
  public Pose2d waitPose(Alliance alliance) {
    return CompAutoField.pose(path.waitPose(), alliance);
  }
}
