package frc.robot.autos;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachine;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;

/**
 * A state machine that drives {@link AutoSegment}s with Trailblazer: an auto ({@link
 * TrailblazerAuto}) or a teleop auto align. Write segments on the Blue side; they are mirrored when
 * the robot is on Red.
 *
 * <p>Start a segment with {@link #drive}, check {@link #atGoal} and {@link #passedMarker} in {@code
 * getNextState}, and hold still with {@link #stopDriving}.
 */
public abstract class TrailblazerRoutine<S extends Enum<S>> extends StateMachine<S> {
  protected final RobotManager robot;
  protected final Trailblazer trailblazer;
  protected final Alliance alliance;

  private boolean started;
  private S timedState;
  private double stateStartSeconds;

  protected TrailblazerRoutine(S initialState, RobotManager robot, Trailblazer trailblazer) {
    super(initialState);
    this.robot = robot;
    this.trailblazer = trailblazer;
    alliance = FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
    timedState = initialState;
  }

  @Override
  public final void periodic() {
    if (!started) {
      started = true;
      timedState = getState();
      stateStartSeconds = trailblazer.nowSeconds();
    }
    if (!beforeStep()) {
      return;
    }
    double now = trailblazer.nowSeconds();
    collectInputs();
    super.periodic();
    afterStep();
    if (getState() != timedState) {
      timedState = getState();
      stateStartSeconds = now;
    }
  }

  /** Whether the robot finished the segment it is driving. */
  protected final boolean atGoal() {
    return trailblazer.atGoal();
  }

  /** Starts driving {@code blueSegment}. */
  protected abstract void drive(AutoSegment blueSegment);

  /** {@code bluePose} on this routine's alliance. */
  protected final Pose2d fieldPose(Pose2d bluePose) {
    return CompAutoField.pose(bluePose, alliance);
  }

  /** Whether the robot passed the point marked with {@code marker}. */
  protected final boolean passedMarker(Enum<?> marker) {
    return trailblazer.passedMarker(marker);
  }

  /** Stops driving and holds still. */
  protected abstract void stopDriving();

  @Override
  protected final boolean timeout(double durationSeconds) {
    double now = trailblazer.nowSeconds();
    if (getState() != timedState) {
      timedState = getState();
      stateStartSeconds = now;
    }
    return (now - stateStartSeconds) > durationSeconds;
  }

  /** Runs after each step of the state machine. */
  void afterStep() {}

  /** Runs before each step; return false to skip this loop's state machine. */
  boolean beforeStep() {
    return true;
  }
}
