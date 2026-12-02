package frc.robot.autos;

import com.team581.autos.AutoSelectionBase;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.robot_manager.RobotManager;
import java.util.function.BiFunction;

/** The autos on the dashboard chooser. Add an auto here to make it selectable. */
public enum AutoSelection implements AutoSelectionBase {
  DO_NOTHING("Do Nothing", DoNothingAuto::new),
  RIGHT_TRENCH("Right Full Auto", RightTrenchAuto::new),
  RIGHT_TRENCH_STRAIGHT_LINE("Right Trench Straight Line", TrailblazerTrenchAuto::new),
  RIGHT_TRENCH_ROTATION_TEST(
      "Post Right Trench Line Rotation Test", TrailblazerTrenchRotationAuto::new);

  private final String displayName;
  private final BiFunction<RobotManager, Trailblazer, TrailblazerAuto<?>> auto;

  AutoSelection(
      String displayName, BiFunction<RobotManager, Trailblazer, TrailblazerAuto<?>> auto) {
    this.displayName = displayName;
    this.auto = auto;
  }

  @Override
  public String toString() {
    return displayName;
  }

  TrailblazerAuto<?> create(RobotManager robot, Trailblazer trailblazer) {
    return auto.apply(robot, trailblazer);
  }
}
