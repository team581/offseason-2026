package frc.robot.autos;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;

/** Drives straight out of the left (depot-side) trench toward the alliance wall. */
public final class LeftTrenchLeaveAuto extends TrailblazerAuto<LeftTrenchLeaveAuto.State> {
  enum State {
    LEAVE_TRENCH,
    DONE
  }

  private static final double TRAVEL_METERS = 2.0;

  /** Named so the Trailblazer preview starts the auto here. */
  private static final Pose2d START = CompAutoField.LEFT_TRENCH_START;

  static final AutoSegment LEAVE_TRENCH_SEGMENT =
      Trailblazer.segment("leave-left-trench")
          .stopAt(CompAutoField.offset(START, -TRAVEL_METERS, 0.0))
          .build();

  LeftTrenchLeaveAuto(RobotManager robot, Trailblazer trailblazer) {
    super(State.LEAVE_TRENCH, START, robot, trailblazer, LEAVE_TRENCH_SEGMENT);
  }

  @Override
  protected void afterTransition(State newState) {
    switch (newState) {
      case LEAVE_TRENCH -> {
        drive(LEAVE_TRENCH_SEGMENT);
        AutoActions.homeSubsystems(robot);
      }
      case DONE -> stopDriving();
    }
  }

  @Override
  protected State getNextState(State currentState) {
    return currentState == State.LEAVE_TRENCH && atGoal() ? State.DONE : currentState;
  }
}
