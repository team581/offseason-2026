package com.team581.trailblazer3;

import static java.util.Objects.requireNonNull;

import com.team581.math.MathHelpers;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.PathClipCheck;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.Follower.PlannedPath;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.concurrent.CompletableFuture;
import java.util.concurrent.Executor;
import java.util.concurrent.Executors;
import java.util.function.DoubleSupplier;
import org.jspecify.annotations.Nullable;

/**
 * Drives the robot along {@link AutoSegment}s. The robot has one Trailblazer, shared by autos and
 * auto align.
 *
 * <ol>
 *   <li>{@link #plan} builds a segment's path on a background thread, so the robot loop never
 *       waits. Segments are written on the Blue side and mirrored for {@code alliance}.
 *   <li>{@link #drive} starts the planned path once {@link #isReady}.
 *   <li>{@link #update} runs every loop and returns the speeds to send to swerve.
 * </ol>
 */
public final class Trailblazer {
  private record Failed(String reason) implements Plan {}

  private record Key(AutoSegment blue, Alliance alliance) {}

  private sealed interface Plan {}

  /**
   * A plan being built. {@code live} plans started from the robot's pose are never retried. {@code
   * requestedAt} is the robot clock when it was asked for, to time how long plans take.
   */
  private record Planning(CompletableFuture<Plan> result, boolean live, double requestedAt) {}

  private record Ready(PlannedPath path, ChassisSpeeds launch, List<PathClipCheck.Clip> clips)
      implements Plan {}

  private static final double PERIOD_SECONDS = 0.020;

  /**
   * Where a robot at {@code pose} moving at {@code fieldSpeeds} will be {@code seconds} from now,
   * assuming it keeps its speed.
   */
  public static Pose2d predict(Pose2d pose, ChassisSpeeds fieldSpeeds, double seconds) {
    if (seconds <= 0.0
        || !Double.isFinite(fieldSpeeds.vxMetersPerSecond)
        || !Double.isFinite(fieldSpeeds.vyMetersPerSecond)
        || !Double.isFinite(fieldSpeeds.omegaRadiansPerSecond)) {
      return pose;
    }
    return new Pose2d(
        pose.getX() + fieldSpeeds.vxMetersPerSecond * seconds,
        pose.getY() + fieldSpeeds.vyMetersPerSecond * seconds,
        pose.getRotation()
            .plus(Rotation2d.fromRadians(fieldSpeeds.omegaRadiansPerSecond * seconds)));
  }

  /**
   * Starts a segment. Add points with {@code through}, {@code stopAt}, and {@code finishThrough}.
   */
  public static AutoSegment.Builder segment(String id) {
    return new AutoSegment.Builder(id);
  }

  private static void logSpeeds(ChassisSpeeds command, ChassisSpeeds measured) {
    double commandedSpeed = MathHelpers.getLinearVelocity(command);
    double measuredSpeed = MathHelpers.getLinearVelocity(measured);
    if (Double.isFinite(commandedSpeed)) {
      DogLog.log("Trailblazer3/CommandedSpeed", commandedSpeed, "m/s");
    }
    if (Double.isFinite(measuredSpeed)) {
      DogLog.log("Trailblazer3/MeasuredSpeed", measuredSpeed, "m/s");
    }
    if (Double.isFinite(command.omegaRadiansPerSecond)) {
      DogLog.log("Trailblazer3/CommandedYawRate", command.omegaRadiansPerSecond, "rad/s");
    }
    if (Double.isFinite(measured.omegaRadiansPerSecond)) {
      DogLog.log("Trailblazer3/MeasuredYawRate", measured.omegaRadiansPerSecond, "rad/s");
    }
  }

  private static Executor newPathThread() {
    return Executors.newSingleThreadExecutor(task -> {
      var thread = new Thread(task, "trailblazer-path-planner");
      thread.setDaemon(true);
      return thread;
    });
  }

  private static Pose2d offset(Pose2d start, double dx, double dy, double turnDegrees) {
    return new Pose2d(
        start.getTranslation().plus(new Translation2d(dx, dy)),
        start.getRotation().plus(Rotation2d.fromDegrees(turnDegrees)));
  }

  private final Follower follower;
  private final TrailblazerConfig config;
  private final Map<Alliance, FieldClearance> fields = new EnumMap<>(Alliance.class);
  private final DoubleSupplier clock;
  private final Executor pathThread;

  /** How many loops the last plan took to come back, so a moving robot is planned from ahead. */
  private int planLoops = 1;

  private @Nullable Planning timedPlanning;

  private final Map<Key, Planning> plans = new HashMap<>();
  private CompletableFuture<Void> warmUp = CompletableFuture.completedFuture(null);
  private @Nullable RuntimeStatus loggedStatus;
  private @Nullable LimitingFactor loggedLimitingFactor;
  private String loggedDiagnostic = "";

  private boolean loggedInfeasible;

  private long loggedPathGeneration = -1;

  private Alliance drivingAlliance = Alliance.Blue;
  private boolean loggedKeepoutViolation;
  private boolean keepoutViolation;

  // ----- Planning -----

  /**
   * @param config the robot's numbers
   * @param blueField the field's keepouts, Blue side
   * @param clock the robot clock, in seconds
   */
  public Trailblazer(TrailblazerConfig config, FieldClearance blueField, DoubleSupplier clock) {
    this(config, blueField, clock, newPathThread());
  }

  /** Runs planning on {@code pathThread} instead of a new background thread (for tests). */
  public Trailblazer(
      TrailblazerConfig config,
      FieldClearance blueField,
      DoubleSupplier clock,
      Executor pathThread) {
    this.config = requireNonNull(config);
    this.clock = requireNonNull(clock);
    this.pathThread = requireNonNull(pathThread);
    follower = new Follower(config, PERIOD_SECONDS);
    for (var alliance : Alliance.values()) {
      fields.put(alliance, blueField.forAlliance(alliance));
    }
    logInitialValues();
  }

  /** Whether the robot finished the segment it is driving. */
  public boolean atGoal() {
    return follower.atGoal();
  }

  /**
   * Where the finished plans of {@code blue} make the bumpers touch a field obstacle, in order.
   * Planning never steers around obstacles, so these are the paths to fix.
   */
  public List<PathClip> clips(List<AutoSegment> blue, Alliance alliance) {
    var blueField = fields.get(Alliance.Blue);
    var clips = new ArrayList<PathClip>();
    for (var segment : blue) {
      if (finished(segment, alliance) instanceof Ready ready) {
        for (var clip : ready.clips()) {
          var point = clip.firstContact().getTranslation();
          clips.add(
              new PathClip(
                  segment.id(),
                  clip.obstacle() == PathClipCheck.FIELD_WALL
                      ? "field wall"
                      : blueField.name(clip.obstacle()).replace('-', ' '),
                  alliance == Alliance.Blue ? point : blueField.field().flipPoint(point),
                  clip));
        }
      }
    }
    return clips;
  }

  /**
   * Starts driving {@code blue}'s plan. Check {@link #isReady} first. Keeps the last command, so a
   * moving finish flows into the next segment; call {@link #stop} first to start from the robot's
   * measured speed instead.
   */
  public void drive(AutoSegment blue, Alliance alliance) {
    if (!(finished(blue, alliance) instanceof Ready ready)) {
      throw new IllegalStateException(blue.id() + " is not planned yet");
    }
    if (!follower.isStaged(ready.path())) {
      follower.activate(ready.path());
    }
    drivingAlliance = alliance;
  }

  /**
   * Starts driving {@code blue} right away, planning it on the robot loop. Only for short paths
   * that can't be planned ahead.
   */
  public void driveNow(AutoSegment blue, Alliance alliance) {
    follower.activate(field(blue, alliance));
    drivingAlliance = alliance;
  }

  /** Throws away the plans for {@code blue}, on both alliances. */
  public void forget(List<AutoSegment> blue) {
    plans
        .entrySet()
        .removeIf(plan -> {
          boolean forget = blue.contains(plan.getKey().blue());
          if (forget) {
            plan.getValue().result().cancel(false);
          }
          return forget;
        });
  }

  /** Whether {@code blue} has a finished plan, from anywhere. */
  public boolean hasPlan(AutoSegment blue, Alliance alliance) {
    return finished(blue, alliance) instanceof Ready;
  }

  /** Whether the robot was inside a keepout at the last {@link #update} while driving. */
  public boolean inKeepout() {
    return keepoutViolation;
  }

  // ----- Driving -----

  /** Whether any of {@code blue} is still being planned. */
  public boolean isPlanning(List<AutoSegment> blue) {
    return plans.entrySet().stream()
        .anyMatch(
            plan -> blue.contains(plan.getKey().blue()) && !plan.getValue().result().isDone());
  }

  /** Whether {@code blue} has a finished plan that can start from {@code pose}. */
  public boolean isReady(AutoSegment blue, Alliance alliance, Pose2d pose) {
    return finished(blue, alliance) instanceof Ready ready && ready.path().acceptsStart(pose);
  }

  public boolean isWarmingUp() {
    return !warmUp.isDone();
  }

  /** The result of the last {@link #update}. */
  public TickResult lastResult() {
    return follower.lastResult();
  }

  /**
   * The first command of {@code blue}'s plan if the robot were at rest at {@code pose}, so swerve
   * can point its wheels before autonomous starts. Zero if the plan can't start there.
   */
  public ChassisSpeeds launchCommand(AutoSegment blue, Alliance alliance, Pose2d pose) {
    return finished(blue, alliance) instanceof Ready ready && ready.path().acceptsStart(pose)
        ? ready.launch()
        : new ChassisSpeeds();
  }

  /** Logs what Trailblazer is doing; {@code command} is what was actually sent to swerve. */
  public void log(ChassisSpeeds command, ChassisSpeeds measuredFieldSpeeds) {
    var result = follower.lastResult();
    if (result.status() != loggedStatus) {
      DogLog.log("Trailblazer3/Status", result.status().name());
      loggedStatus = result.status();
    }
    if (result.status() == RuntimeStatus.RUNNING) {
      DogLog.log("Trailblazer3/CommandFieldSpeeds", command);
      logSpeeds(command, measuredFieldSpeeds);
      if (result.limitingFactor() != loggedLimitingFactor) {
        DogLog.log("Trailblazer3/LimitingFactor", result.limitingFactor().name());
        loggedLimitingFactor = result.limitingFactor();
      }
      follower
          .currentTargetPose()
          .ifPresent(target -> DogLog.log("Trailblazer3/TargetPose", target));
    }
    logPlannedPath();
    if (keepoutViolation != loggedKeepoutViolation) {
      DogLog.log("Trailblazer3/KeepoutViolation", keepoutViolation);
      loggedKeepoutViolation = keepoutViolation;
    }
    if (!result.diagnostic().equals(loggedDiagnostic)) {
      DogLog.log("Trailblazer3/Diagnostic", result.diagnostic());
      loggedDiagnostic = result.diagnostic();
    }
    if (result.infeasible() != loggedInfeasible) {
      DogLog.log("Trailblazer3/Infeasible", result.infeasible());
      loggedInfeasible = result.infeasible();
    }
  }

  /** Logs the path being driven when it changes. */
  public void logPlannedPath() {
    long generation = follower.pathGeneration();
    if (generation != loggedPathGeneration) {
      loggedPathGeneration = generation;
      DogLog.log("Trailblazer3/PlannedPath", follower.sampledPathPoses(Follower.PATH_LOG_SPACING));
      DogLog.log(
          "Trailblazer3/Clips",
          follower.clips(fields.get(drivingAlliance)).stream()
              .map(clip ->
                  String.format(
                      Locale.ROOT,
                      "%s at (%.2f, %.2f), %.0f cm deep",
                      clip.obstacleLabel(),
                      clip.firstContact().getX(),
                      clip.firstContact().getY(),
                      clip.depthMeters() * 100))
              .toArray(String[]::new));
    }
  }

  /** The robot clock, in seconds. */
  public double nowSeconds() {
    return clock.getAsDouble();
  }

  // ----- Telemetry -----

  /** Whether the robot passed the point marked with {@code marker} in this segment. */
  public boolean passedMarker(Enum<?> marker) {
    return follower.passedMarker(requireNonNull(marker));
  }

  /**
   * Starts planning {@code blue} from {@code start}, unless a plan that can start there is already
   * done or on its way. For a robot that is still, see {@link #plan(AutoSegment, Alliance, Pose2d,
   * ChassisSpeeds)}.
   */
  public void plan(AutoSegment blue, Alliance alliance, Pose2d start) {
    plan(blue, alliance, start, new ChassisSpeeds());
  }

  /**
   * Like {@link #plan(AutoSegment, Alliance, Pose2d)}, for a robot at {@code pose} that may be
   * moving at {@code fieldSpeeds}. The new plan starts where the robot will be once it is ready (as
   * long as the last plan took), so it can still start from there instead of being planned again.
   */
  public void plan(AutoSegment blue, Alliance alliance, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    var key = new Key(blue, alliance);
    var planning = plans.get(key);
    if (planning != null) {
      if (!planning.result().isDone()) {
        return;
      }
      timePlan(planning);
      var plan = planning.result().join();
      if ((plan instanceof Ready ready && ready.path().acceptsStart(pose))
          || (plan instanceof Failed && planning.live())) {
        return;
      }
    }
    var start = predict(pose, fieldSpeeds, planLoops * PERIOD_SECONDS);
    plans.put(
        key,
        new Planning(
            CompletableFuture.supplyAsync(() -> build(key, start), pathThread),
            true,
            clock.getAsDouble()));
  }

  /** Why planning {@code blue} failed, or null if it has not. */
  public @Nullable String planFailure(AutoSegment blue, Alliance alliance) {
    return finished(blue, alliance) instanceof Failed failed ? failed.reason() : null;
  }

  // ----- Warm up -----

  /** Plans segments one after another, each starting where the one before it ends. */
  public void planInOrder(List<AutoSegment> blue, Alliance alliance, Pose2d start) {
    var nextStart = CompletableFuture.completedFuture(start);
    for (var segment : blue) {
      var key = new Key(segment, alliance);
      var result = nextStart.thenApplyAsync(pose -> build(key, pose), pathThread);
      plans.put(key, new Planning(result, false, clock.getAsDouble()));
      nextStart =
          result.thenApply(plan ->
              plan instanceof Ready ready
                  ? ready.path().endPose()
                  : field(segment, alliance).endPose());
    }
  }

  /** Stops following; {@link #update} commands zero until the next drive. */
  public void stop() {
    follower.cancel();
  }

  /** Runs one loop of path following and returns the field-relative speeds to send to swerve. */
  public TickResult update(Pose2d pose, ChassisSpeeds measuredFieldSpeeds) {
    return update(pose, measuredFieldSpeeds, null);
  }

  /**
   * Runs one loop with the measured robot-relative wheel directions, so a segment that starts from
   * rest waits for the wheels to point along the path before its references start.
   */
  public TickResult update(
      Pose2d pose, ChassisSpeeds measuredFieldSpeeds, double @Nullable [] moduleAnglesRadians) {
    var result =
        follower.update(clock.getAsDouble(), pose, measuredFieldSpeeds, moduleAnglesRadians);
    // Logged only: the follower never sees obstacles.
    keepoutViolation =
        result.status() == RuntimeStatus.RUNNING && fields.get(drivingAlliance).clearance(pose) < 0;
    return result;
  }

  /**
   * Plans and follows practice paths from {@code start} on the background thread, so the first real
   * path isn't slowed by Java loading and compiling Trailblazer.
   */
  public void warmUp(Pose2d start) {
    warmUp = CompletableFuture.runAsync(() -> practice(start), pathThread);
  }

  // ----- Helpers -----

  /** Runs on the background thread. */
  private Plan build(Key key, Pose2d start) {
    var segment = field(key.blue(), key.alliance());
    try {
      var path = follower.plan(segment, start);
      var first = follower.previewLaunch(path);
      boolean usable =
          first.status() == RuntimeStatus.RUNNING
              && first.diagnostic().isEmpty()
              && !first.infeasible();
      return new Ready(
          path,
          usable ? first.commandedFieldSpeeds() : new ChassisSpeeds(),
          path.clips(fields.get(key.alliance())));
    } catch (RuntimeException exception) {
      var reason = segment.id() + ": " + exception;
      DriverStation.reportWarning("Trailblazer3 " + reason, false);
      return new Failed(reason);
    }
  }

  private AutoSegment field(AutoSegment blue, Alliance alliance) {
    return blue.forAlliance(alliance, fields.get(Alliance.Blue).field());
  }

  private @Nullable Plan finished(AutoSegment blue, Alliance alliance) {
    var planning = plans.get(new Key(blue, alliance));
    return planning == null ? null : planning.result().getNow(null);
  }

  /** Logs every key once so DogLog sets them up before the first match loop. */
  private void logInitialValues() {
    DogLog.log("Trailblazer3/Status", RuntimeStatus.IDLE.name());
    DogLog.log("Trailblazer3/CommandFieldSpeeds", new ChassisSpeeds());
    logSpeeds(new ChassisSpeeds(), new ChassisSpeeds());
    DogLog.log("Trailblazer3/LimitingFactor", LimitingFactor.NONE.name());
    DogLog.log("Trailblazer3/TargetPose", Pose2d.kZero);
    DogLog.log("Trailblazer3/PlannedPath", new Pose2d[0]);
    DogLog.log("Trailblazer3/Diagnostic", "");
    DogLog.log("Trailblazer3/Infeasible", false);
    DogLog.log("Trailblazer3/KeepoutViolation", false);
    DogLog.log("Trailblazer3/Clips", new String[0]);
  }

  private void practice(Pose2d start) {
    double dt = PERIOD_SECONDS;
    var practice = new Follower(config, dt);
    var field = fields.get(Alliance.Blue);
    var straight = segment("warm-up-straight").stopAt(offset(start, -3.0, 0.0, 0.0)).build();
    var curved =
        segment("warm-up-curved")
            .maxSpeed(3.0)
            .through(offset(start, -1.4, 0.0, 0.0).getTranslation())
            .within(0.25)
            .face(175.0)
            .stopAt(offset(start, -2.2, 0.25, 165.0 - start.getRotation().getDegrees()))
            .build();
    double time = 1.0;
    for (int pass = 0; pass < 10; pass++) {
      var path = practice.plan(pass % 2 == 0 ? straight : curved, start);
      path.clips(field);
      practice.previewLaunch(path);
      practice.activate(path);
      practice.sampledPathPoses(Follower.PATH_LOG_SPACING);
      Pose2d pose = start;
      ChassisSpeeds speeds = new ChassisSpeeds();
      for (int i = 0; i < 150; i++) {
        time += i == 30 ? 0.15 : dt;
        speeds = practice.update(time, pose, speeds).commandedFieldSpeeds();
        practice.currentTargetPose();
        pose =
            new Pose2d(
                pose.getX() + speeds.vxMetersPerSecond * dt,
                pose.getY() + speeds.vyMetersPerSecond * dt,
                pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * dt)));
      }
      practice.cancel();
    }
  }

  /** Learns how many loops plans take from the first time a finished one is seen. */
  private void timePlan(Planning planning) {
    if (!planning.live() || planning.equals(timedPlanning)) {
      return;
    }
    timedPlanning = planning;
    double loops = (clock.getAsDouble() - planning.requestedAt()) / PERIOD_SECONDS;
    if (Double.isFinite(loops)) {
      planLoops = (int) Math.max(1, Math.min(10, Math.round(loops)));
    }
  }
}
