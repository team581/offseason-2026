package frc.robot.autos;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.PathClip;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachine;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import org.jspecify.annotations.Nullable;

/**
 * An auto: a state machine that drives {@link AutoSegment}s. Write it on the Blue side; it is
 * mirrored when the robot is on Red.
 *
 * <p>Pass every segment the auto drives to the constructor, in order. Trailblazer plans them while
 * the robot is disabled, so the auto never waits for a path.
 */
public abstract class TrailblazerAuto<S extends Enum<S>> extends StateMachine<S> {
  private static final double START_POSITION_TOLERANCE_METERS = 0.25;
  private static final double START_HEADING_TOLERANCE_DEGREES = 15.0;

  protected final RobotManager robot;
  protected final Trailblazer trailblazer;
  protected final Alliance alliance;
  private final Pose2d startPose;
  private final List<AutoSegment> segments;

  /** A segment {@link #drive} started whose plan isn't ready yet; the auto pauses until it is. */
  private @Nullable AutoSegment waitingFor;

  private boolean planFailed;
  private boolean plannedAhead;
  private boolean started;
  private S timedState;
  private double stateStartSeconds;
  private String loggedWaitingFor = "";

  protected TrailblazerAuto(
      S initialState,
      Pose2d blueStartPose,
      RobotManager robot,
      Trailblazer trailblazer,
      AutoSegment... blueSegments) {
    super(initialState);
    this.robot = robot;
    this.trailblazer = trailblazer;
    alliance = FmsUtil.isRedAlliance() ? Alliance.Red : Alliance.Blue;
    startPose = fieldPose(blueStartPose);
    segments = List.of(blueSegments);
    timedState = initialState;
  }

  // ----- For autos -----

  @Override
  public final void periodic() {
    if (!started) {
      started = true;
      timedState = getState();
      stateStartSeconds = trailblazer.nowSeconds();
    }
    if (waitingFor != null) {
      continueDrive(robot.localization.getPose());
      if (planFailed) {
        robot.idleRequest();
      }
    }
    if (!canDrive()) {
      return;
    }
    double now = trailblazer.nowSeconds();
    collectInputs();
    super.periodic();
    if (planFailed) {
      robot.idleRequest();
    }
    if (getState() != timedState) {
      timedState = getState();
      stateStartSeconds = now;
    }
  }

  private void continueDrive(Pose2d pose) {
    var segment = waitingFor;
    trailblazer.plan(segment, alliance, pose);
    if (trailblazer.isReady(segment, alliance, pose)) {
      trailblazer.drive(segment, alliance);
      waitingFor = null;
    } else {
      trailblazer.stop();
      var failure = trailblazer.planFailure(segment, alliance);
      if (failure == null) {
        logWaitingFor(segment.id());
        return;
      }
      waitingFor = null;
      planFailed = true;
      DogLog.log("Trailblazer3/PathPreparationFailure", failure);
    }
    logWaitingFor("");
  }

  private void logWaitingFor(String segmentId) {
    if (!segmentId.equals(loggedWaitingFor)) {
      DogLog.log("Trailblazer3/WaitingForPath", segmentId);
      loggedWaitingFor = segmentId;
    }
  }

  /** Whether the robot finished the segment it is driving. */
  protected final boolean atGoal() {
    return trailblazer.atGoal();
  }

  /** Starts driving {@code blueSegment}. */
  protected final void drive(AutoSegment blueSegment) {
    waitingFor = null;
    planFailed = false;
    if (segments.contains(blueSegment)) {
      waitingFor = blueSegment;
      if (started) {
        continueDrive(robot.localization.getPose());
      }
    } else {
      trailblazer.driveNow(blueSegment, alliance);
    }
    DogLog.log(
        "Trailblazer3/AuthoredWaypoints/" + blueSegment.id(),
        blueSegment.goals().stream().map(goal -> fieldPose(goal.pose())).toArray(Pose2d[]::new));
  }

  /** {@code bluePose} on this auto's alliance. */
  protected final Pose2d fieldPose(Pose2d bluePose) {
    return CompAutoField.pose(bluePose, alliance);
  }

  /** Whether the robot passed the point marked with {@code marker}. */
  protected final boolean passedMarker(Enum<?> marker) {
    return trailblazer.passedMarker(marker);
  }

  // ----- For Autos -----

  /** Re-plans {@code blueSegment} from where the robot is now if it moved since it was planned. */
  protected final void prepareNext(AutoSegment blueSegment) {
    trailblazer.plan(blueSegment, alliance, robot.localization.getPose());
  }

  /** Stops driving and holds still, for shooting or waiting. */
  protected final void stopDriving() {
    waitingFor = null;
    planFailed = false;
    trailblazer.stop();
  }

  @Override
  protected final boolean timeout(double durationSeconds) {
    double now = trailblazer.nowSeconds();
    if (getState() != timedState) {
      timedState = getState();
      stateStartSeconds = now;
    }
    return (now - stateStartSeconds) > durationSeconds;
  }

  /** Whether the auto is driving (not waiting for a plan or stopped by a failed one). */
  final boolean canDrive() {
    return waitingFor == null && !planFailed;
  }

  /** Where this auto's finished plans make the bumpers touch an obstacle. */
  final List<PathClip> clips() {
    return trailblazer.clips(segments, alliance);
  }

  final void forgetPlans() {
    trailblazer.forget(segments);
  }

  final boolean hasPlannedAhead() {
    return plannedAhead;
  }

  /** Whether the robot is close enough to {@link #startPose} for the planned paths to fit. */
  final boolean isNearStartPose(Pose2d pose) {
    return pose.getTranslation().getDistance(startPose.getTranslation())
            <= START_POSITION_TOLERANCE_METERS
        && MathUtil.isNear(
            0,
            pose.getRotation().minus(startPose.getRotation()).getDegrees(),
            START_HEADING_TOLERANCE_DEGREES);
  }

  final boolean isPlanning() {
    return trailblazer.isPlanning(segments);
  }

  /** Plans every segment while disabled; in autonomous, also sets up the first state. */
  final void prepareWhileDisabled(Pose2d pose, boolean autonomous, boolean stageLaunch) {
    if (!plannedAhead) {
      trailblazer.planInOrder(
          segments, alliance, stageLaunch && isNearStartPose(pose) ? pose : startPose);
      plannedAhead = true;
    }
    if (!autonomous) {
      return;
    }
    initializeState();
    if (waitingFor == null) {
      return;
    }
    if (stageLaunch && isNearStartPose(pose)) {
      trailblazer.plan(waitingFor, alliance, pose);
    }
    if (trailblazer.hasPlan(waitingFor, alliance)) {
      // Shows the first path in telemetry before autonomous starts.
      trailblazer.drive(waitingFor, alliance);
    }
  }

  /** The first command of the first segment, so swerve can point its wheels while disabled. */
  final ChassisSpeeds stagedLaunch(Pose2d pose) {
    return waitingFor != null && isNearStartPose(pose)
        ? trailblazer.launchCommand(waitingFor, alliance, pose)
        : new ChassisSpeeds();
  }

  /** Where the auto expects the robot to start, on this auto's alliance. */
  final Pose2d startPose() {
    return startPose;
  }
}
