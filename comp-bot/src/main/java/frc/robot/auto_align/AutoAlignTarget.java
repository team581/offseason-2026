package frc.robot.auto_align;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import java.util.function.BooleanSupplier;

/** Where auto align can drive to. Add a target here to make it selectable. */
public enum AutoAlignTarget {
  HUB_FRONT(HubFrontAlign::new, HubFrontAlign.READY, HubFrontAlign.NOT_READY),
  RIGHT_TRENCH(RightTrenchAlign::new, RightTrenchAlign.READY, RightTrenchAlign.NOT_READY);

  private interface Factory {
    AlignRoutine<AutoAlignState> create(
        RobotManager robot, Trailblazer trailblazer, BooleanSupplier mechanismReady);
  }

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

  private final Factory factory;
  private final List<AutoSegment> ready;
  private final List<AutoSegment> notReady;

  AutoAlignTarget(Factory factory, List<AutoSegment> ready, List<AutoSegment> notReady) {
    this.factory = factory;
    this.ready = ready;
    this.notReady = notReady;
  }

  public Pose2d finalPose(Alliance alliance) {
    return CompAutoField.pose(ready.get(ready.size() - 1).endPose(), alliance);
  }

  /** Where the robot waits for the mechanism. */
  public Pose2d waitPose(Alliance alliance) {
    return CompAutoField.pose(notReady.get(0).endPose(), alliance);
  }

  AlignRoutine<AutoAlignState> create(
      RobotManager robot, Trailblazer trailblazer, BooleanSupplier mechanismReady) {
    return factory.create(robot, trailblazer, mechanismReady);
  }
}
