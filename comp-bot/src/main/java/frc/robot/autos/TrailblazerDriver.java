package frc.robot.autos;

import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.model.TickResult;
import com.team581.trailblazer3.runtime.Trailblazer;
import com.team581.util.profiling.LoopTiming;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.robot_manager.RobotManager;
import frc.robot.swerve.Swerve.TrajectoryOwner;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import org.jspecify.annotations.Nullable;

/**
 * The one Trailblazer 3 follower tick shared by autonomous and teleop: {@code update} → command
 * selection (first tick, bump override, velocity step) → swerve → {@code Trailblazer3/*} telemetry.
 */
public final class TrailblazerDriver {
  /** Loop timing keys, kept separate per caller so autonomous timing comparisons stay clean. */
  public record Timing(String followerUpdate, String telemetry) {}

  public static final Timing AUTOS =
      new Timing("Scheduler/Autos/FollowerUpdate", "Scheduler/Autos/Telemetry");

  public static final Timing AUTO_ALIGN =
      new Timing("Scheduler/AutoAlign/FollowerUpdate", "Scheduler/AutoAlign/Telemetry");

  static Executor createPathExecutor() {
    return Executors.newSingleThreadExecutor(task -> {
      var worker = new Thread(task, "trailblazer-path-planner");
      worker.setDaemon(true);
      return worker;
    });
  }

  private final RobotManager robot;
  private final Trailblazer trailblazer;
  private final Executor pathExecutor;
  private final AutoTelemetry telemetry;

  public TrailblazerDriver(RobotManager robot, Trailblazer trailblazer) {
    this(robot, trailblazer, createPathExecutor());
  }

  TrailblazerDriver(RobotManager robot, Trailblazer trailblazer, Executor pathExecutor) {
    this.robot = requireNonNull(robot);
    this.trailblazer = requireNonNull(trailblazer);
    this.pathExecutor = requireNonNull(pathExecutor);
    this.telemetry = new AutoTelemetry(trailblazer);
  }

  /**
   * Runs one follower tick and sends the command to swerve.
   *
   * @param firstTick apply the command directly instead of interpolating (autonomous enable)
   * @param allowBumpOverride whether the bump crossing override may replace the follower command
   */
  public TickResult drive(
      Timing timing, boolean firstTick, boolean allowBumpOverride, Alliance alliance) {
    return drive(timing, firstTick, allowBumpOverride, alliance, null, null);
  }

  /** Single background executor used for all off-loop path preparation. */
  public Executor pathExecutor() {
    return pathExecutor;
  }

  public RobotManager robot() {
    return robot;
  }

  /** Resets follower telemetry de-duplication so a new teleop run logs fresh values. */
  public void startRun() {
    telemetry.endRun();
  }

  public Trailblazer trailblazer() {
    return trailblazer;
  }

  TickResult drive(
      Timing timing,
      boolean firstTick,
      boolean allowBumpOverride,
      Alliance alliance,
      @Nullable AutoSelection selection,
      @Nullable TrailblazerAuto<?> auto) {
    var pose = robot.localization.getPose();
    var measuredSpeeds = robot.swerve.getFieldRelativeSpeeds();
    long followerStart = LoopTiming.start();
    // Robot.java builds the follower on Utils::getCurrentTimeSeconds, so this is the same clock.
    double plannerTime = trailblazer.nowSeconds();
    TickResult result = trailblazer.update(plannerTime, pose, measuredSpeeds);
    LoopTiming.end(timing.followerUpdate(), followerStart);
    var crossingState = robot.localization.imu.bumpCrossingTracker.getState();
    boolean bumpOverride =
        allowBumpOverride && AutoActions.hasBumpCrossingOverride(result, crossingState);
    var command =
        bumpOverride
            ? AutoActions.bumpCrossingCommand(result, crossingState, alliance)
            : result.commandedFieldSpeeds();
    // Apply the first endpoint directly so the disabled launch never ramps back from rest.
    if (firstTick || bumpOverride) {
      robot.swerve.setDirectTrajectoryCommand(
          command, bumpOverride ? TrajectoryOwner.BUMP : TrajectoryOwner.FIRST_ENABLED);
    } else {
      robot.swerve.setTrajectoryCommand(command, result.velocityStep());
    }
    long telemetryStart = LoopTiming.start();
    if (selection != null && auto != null) {
      telemetry.logStep(selection, auto, firstTick);
    }
    telemetry.logFollower(result, command, measuredSpeeds, firstTick);
    LoopTiming.end(timing.telemetry(), telemetryStart);
    return result;
  }

  AutoTelemetry telemetry() {
    return telemetry;
  }
}
