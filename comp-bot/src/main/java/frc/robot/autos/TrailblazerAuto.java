package frc.robot.autos;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.PathClip;
import com.team581.trailblazer3.Trailblazer;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import org.jspecify.annotations.Nullable;

/**
 * An auto: a {@link TrailblazerRoutine} that starts at a known pose. Write it on the Blue side; it
 * is mirrored when the robot is on Red.
 *
 * <p>Pass every segment the auto drives to the constructor, in order. Trailblazer plans them while
 * the robot is disabled, so the auto never waits for a path.
 */
public abstract class TrailblazerAuto<S extends Enum<S>> extends TrailblazerRoutine<S> {
  private static final double START_POSITION_TOLERANCE_METERS = 0.25;
  private static final double START_HEADING_TOLERANCE_DEGREES = 15.0;

  private final Pose2d startPose;
  private final List<AutoSegment> segments;

  /** A segment {@link #drive} started whose plan isn't ready yet; the auto pauses until it is. */
  private @Nullable AutoSegment waitingFor;

  private boolean planFailed;
  private boolean plannedAhead;
  private boolean started;
  private String loggedWaitingFor = "";
  private String loggedFailure = "";

  /** The segment {@link #driveLive} was last asked for, so its plan is thrown away too. */
  private @Nullable AutoSegment liveSegment;

  protected TrailblazerAuto(
      S initialState,
      Pose2d blueStartPose,
      RobotManager robot,
      Trailblazer trailblazer,
      AutoSegment... blueSegments) {
    super(initialState, robot, trailblazer);
    startPose = fieldPose(blueStartPose);
    segments = List.of(blueSegments);
  }

  private void continueDrive(Pose2d pose) {
    var segment = waitingFor;
    switch (trailblazer.prepare(segment, alliance, pose, robot.swerve.getFieldRelativeSpeeds())) {
      case READY -> {
        trailblazer.drive(segment, alliance);
        waitingFor = null;
        logWaitingFor("");
      }
      case PLANNING -> {
        trailblazer.stop();
        logWaitingFor(segment.id());
      }
      case FAILED -> fail(trailblazer.planFailure(segment, alliance));
    }
  }

  /** Gives up on driving: the auto idles for the rest of autonomous. */
  private void fail(String reason) {
    trailblazer.stop();
    waitingFor = null;
    planFailed = true;
    logWaitingFor("");
    logFailure(reason);
  }

  private void logFailure(String reason) {
    if (!reason.equals(loggedFailure)) {
      DogLog.log("Trailblazer3/PathPreparationFailure", reason);
      loggedFailure = reason;
    }
  }

  private void logWaitingFor(String segmentId) {
    if (!segmentId.equals(loggedWaitingFor)) {
      DogLog.log("Trailblazer3/WaitingForPath", segmentId);
      loggedWaitingFor = segmentId;
    }
  }

  /**
   * Starts driving {@code blueSegment}, which has to be one of the segments passed to the
   * constructor. The auto pauses until its plan can start from where the robot is.
   */
  @Override
  protected final void drive(AutoSegment blueSegment) {
    waitingFor = null;
    planFailed = false;
    if (!segments.contains(blueSegment)) {
      fail(blueSegment.id() + " was never planned: pass it to the auto's constructor");
      return;
    }
    waitingFor = blueSegment;
    if (started) {
      continueDrive(robot.localization.getPose());
    }
    DogLog.log(
        "Trailblazer3/AuthoredWaypoints/" + blueSegment.id(),
        blueSegment.goals().stream().map(goal -> fieldPose(goal.pose())).toArray(Pose2d[]::new));
  }

  /**
   * Drives a segment that wasn't planned ahead, for going back to a spot the robot was pushed off.
   * Call it every loop: the plan is built on the background thread, and until it is ready the robot
   * holds still while the auto keeps running.
   */
  protected final void driveLive(AutoSegment blueSegment) {
    liveSegment = blueSegment;
    var pose = robot.localization.getPose();
    switch (trailblazer.prepare(
        blueSegment, alliance, pose, robot.swerve.getFieldRelativeSpeeds())) {
      case READY -> trailblazer.drive(blueSegment, alliance);
      case PLANNING -> {}
      case FAILED -> logFailure(trailblazer.planFailure(blueSegment, alliance));
    }
  }

  /** Re-plans {@code blueSegment} from where the robot is now if it moved since it was planned. */
  protected final void prepareNext(AutoSegment blueSegment) {
    trailblazer.plan(blueSegment, alliance, robot.localization.getPose());
  }

  /** Stops driving and holds still, for shooting or waiting. */
  @Override
  protected final void stopDriving() {
    waitingFor = null;
    planFailed = false;
    trailblazer.stop();
  }

  // ----- Used by Autos -----

  @Override
  void afterStep() {
    if (planFailed) {
      robot.idleRequest();
    }
  }

  @Override
  boolean beforeStep() {
    started = true;
    if (waitingFor != null) {
      continueDrive(robot.localization.getPose());
      if (planFailed) {
        robot.idleRequest();
      }
    }
    return canDrive();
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
    if (liveSegment != null) {
      trailblazer.forget(ImmutableList.of(liveSegment));
    }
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

  /**
   * Plans every segment while disabled; in autonomous, also sets up the first state. With {@code
   * planFromPose}, a robot sitting near the start pose plans from where it actually is.
   */
  final void prepareWhileDisabled(Pose2d pose, boolean autonomous, boolean planFromPose) {
    if (!plannedAhead) {
      trailblazer.planInOrder(
          segments, alliance, planFromPose && isNearStartPose(pose) ? pose : startPose);
      plannedAhead = true;
    }
    if (!autonomous) {
      return;
    }
    initializeState();
    if (waitingFor == null) {
      return;
    }
    if (planFromPose && isNearStartPose(pose)) {
      trailblazer.plan(waitingFor, alliance, pose);
    }
    if (trailblazer.hasPlan(waitingFor, alliance)) {
      // Shows the first path in telemetry before autonomous starts.
      trailblazer.drive(waitingFor, alliance);
    }
  }

  /** Where the auto expects the robot to start, on this auto's alliance. */
  final Pose2d startPose() {
    return startPose;
  }
}
