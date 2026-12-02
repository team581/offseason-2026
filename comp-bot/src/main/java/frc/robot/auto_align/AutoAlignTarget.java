package frc.robot.auto_align;

import static frc.robot.config.CompAutoField.HUB_FRONT_SHOT;
import static frc.robot.config.CompAutoField.RIGHT_TRENCH_ALIGNTARGET;

import com.team581.trailblazer3.AlignPath;
import com.team581.trailblazer3.Trailblazer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;

/**
 * Where auto align can drive to. Each path is written from its target: the target is (0, 0) and +x
 * is the way the robot faces when it arrives, so {@code through(-1.0, 0.0)} is a meter in front.
 */
public enum AutoAlignTarget {
  HUB_FRONT(
      Trailblazer.segment("auto-align-hub_front")
          .through(-1.0, 0.0)
          .within(0.15)
          .waitAt(-0.127, 0.0, 180.0)
          .stopAt(0.0, 0.0, 180.0)
          .alignAt(HUB_FRONT_SHOT)),
  RIGHT_TRENCH(
      Trailblazer.segment("auto-align-right_trench")
          .through(1.25, 0.0)
          .within(0.25)
          .waitAt(0.127, 0.0, 0.0)
          .stopAt(0.0, 0.0, 0.0)
          .alignAt(RIGHT_TRENCH_ALIGNTARGET));

  /** The target whose final pose is closest to {@code robotPose}. */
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

  AutoAlignTarget(AlignPath path) {
    this.path = path;
  }

  public Pose2d finalPose(Alliance alliance) {
    return CompAutoField.pose(path.finalPose(), alliance);
  }

  /** Where the robot waits for the mechanism. */
  public Pose2d waitPose(Alliance alliance) {
    return CompAutoField.pose(path.waitPose(), alliance);
  }
}
