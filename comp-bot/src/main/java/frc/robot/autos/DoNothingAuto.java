package frc.robot.autos;

import com.team581.trailblazer3.Trailblazer;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.robot_manager.RobotManager;

/** Does nothing. */
final class DoNothingAuto extends TrailblazerAuto<DoNothingAuto.State> {
  enum State {
    IDLE
  }

  DoNothingAuto(RobotManager robot, Trailblazer trailblazer) {
    super(State.IDLE, Pose2d.kZero, robot, trailblazer);
  }
}
