package com.team581.trailblazer3;

import static java.util.Objects.requireNonNull;

import com.google.common.collect.ImmutableList;
import com.google.common.primitives.Doubles;
import com.team581.math.MathHelpers;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.PathClipCheck;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.Follower.Drawing;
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
import java.util.Objects;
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
 *   <li>{@link #driveFrom} starts a segment from wherever the robot is and however it is moving.
 *       Its path is built on a background thread, so the robot loop never waits. Segments are
 *       written on the Blue side and mirrored for {@code alliance}.
 *   <li>{@link #plan} and {@link #planInOrder} build paths ahead of time, while disabled.
 *   <li>{@link #update} runs every loop and returns the speeds to send to swerve.
 * </ol>
 */
public final class Trailblazer {
  /** How far {@link #driveFrom} has got with starting a segment. */
  public enum Preparation {
    /** The robot is following its path. */
    READY,
    /** The robot is turning its velocity toward the first point while the path is planned. */
    PLANNING,
    /** It can't be planned; see {@link #planFailure}. It stays failed until {@link #forget}. */
    FAILED
  }

  /** What was drawn for one version of the path being driven. */
  private record Drawn(long generation, int revision, CompletableFuture<Drawing> result) {}

  private record Failed(String reason) implements Plan {}

  private record Key(AutoSegment blue, Alliance alliance) {}

  private sealed interface Plan {}

  /** A plan being built. {@code live} plans started from the robot's pose are never retried. */
  private record Planning(CompletableFuture<Plan> result, boolean live) {}

  private record Ready(PlannedPath path, List<PathClipCheck.Clip> clips) implements Plan {}

  private static final double PERIOD_SECONDS = 0.020;
  private static final long NOT_DRAWN = -1;
  private static final Drawing NOTHING_DRAWN =
      new Drawing(ImmutableList.of(), ImmutableList.of(), 0, ImmutableList.of());

  /** Starts a segment. Add points with {@code point}; the robot stops at the last one. */
  public static AutoSegment.Builder segment(String id) {
    return new AutoSegment.Builder(id);
  }

  private static void log(Drawing drawing) {
    // Before the path, so that a reader never sees a new path with the last one's speeds
    DogLog.log("Trailblazer3/PlannedTopSpeed", drawing.topSpeed(), "m/s");
    DogLog.log("Trailblazer3/PlannedSpeeds", Doubles.toArray(drawing.speeds()));
    DogLog.log("Trailblazer3/PlannedPath", drawing.poses().toArray(Pose2d[]::new));
    DogLog.log(
        "Trailblazer3/Clips",
        drawing.clips().stream()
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

  /** The segment whose path isn't being followed yet, while the robot turns toward it. */
  private @Nullable Key entering;

  private final Map<Key, Planning> plans = new HashMap<>();
  private CompletableFuture<Void> warmUp = CompletableFuture.completedFuture(null);
  private @Nullable RuntimeStatus loggedStatus;
  private @Nullable LimitingFactor loggedLimitingFactor;
  private @Nullable Rotation2d loggedHeadingOverride;

  private String loggedDiagnostic = "";

  private boolean loggedInfeasible;
  private @Nullable Ready driving;
  private @Nullable Drawn drawn;
  private long loggedGeneration = NOT_DRAWN;
  private int loggedRevision;
  private MotionTiming timing = new MotionTiming("", 0);

  /** Times the segment being prepared, until it takes over from the one being driven. */
  private @Nullable MotionTiming nextTiming;

  private final MotionPrediction prediction;
  private Pose2d lastPose = Pose2d.kZero;
  private double lastUpdate;

  private MotionPrediction.@Nullable Source loggedPredictionSource;
  private Alliance drivingAlliance = Alliance.Blue;
  private boolean loggedKeepoutViolation;

  // ----- Planning -----

  private boolean keepoutViolation;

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
    prediction = new MotionPrediction(config, PERIOD_SECONDS);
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
    // While disabled, the same path is driven again every loop: time it from the last one.
    boolean restarted = follower.isInstalledAndUnstarted(ready.path());
    entering = null;
    if (!restarted) {
      handOff();
      follower.activate(ready.path());
    }
    var next = nextTiming;
    nextTiming = null;
    timing =
        next != null && next.segment().equals(blue.id())
            ? next
            : new MotionTiming(blue.id(), clock.getAsDouble());
    if (!restarted || next != null) {
      logTimings();
    }
    driving = ready;
    drivingAlliance = alliance;
  }

  /**
   * Drives {@code blue} from wherever the robot is and however it is moving. Call it until it says
   * something other than {@code PLANNING}.
   *
   * <p>The robot never waits. If there is no plan that fits how it is moving, it starts turning its
   * velocity toward the first point right away, while the path from there is planned, and {@link
   * #update} switches to the path. A robot that is already following a segment goes on from the
   * last command; call {@link #stop} first to start from the measured speed instead.
   */
  public Preparation driveFrom(
      AutoSegment blue, Alliance alliance, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    var key = new Key(blue, alliance);
    if (key.equals(entering)) {
      followPathOnceReady(pose, fieldSpeeds);
      if (driving != null) {
        return Preparation.READY;
      }
    }
    if (isFollowing(blue, alliance)) {
      return Preparation.READY;
    }
    if (planFailure(blue, alliance) != null && plans.get(key).live()) {
      return Preparation.FAILED;
    }
    if (key.equals(entering)) {
      return Preparation.PLANNING;
    }
    if (!Follower.canStart(pose, fieldSpeeds)) {
      var failed = new Failed(blue.id() + ": can't start from " + pose + " at " + fieldSpeeds);
      plans.put(key, new Planning(CompletableFuture.completedFuture(failed), true));
      return Preparation.FAILED;
    }
    double now = clock.getAsDouble();
    var next = nextTiming;
    if (next == null || !next.segment().equals(blue.id())) {
      next = new MotionTiming(blue.id(), now);
      nextTiming = next;
    }
    if (finished(blue, alliance) instanceof Ready ready
        && ready.path().acceptsStart(pose, fieldSpeeds)) {
      next.mark(MotionTiming.Event.PLAN_READY, now);
      drive(blue, alliance);
      return Preparation.READY;
    }
    handOff();
    timing = next;
    nextTiming = null;
    logTimings();
    enter(key, pose, fieldSpeeds);
    return Preparation.PLANNING;
  }

  /**
   * Throws away the plans for {@code blue}, on both alliances. Stops a robot that is waiting for
   * one of them.
   */
  public void forget(List<AutoSegment> blue) {
    if (entering != null && blue.contains(entering.blue())) {
      stop();
    }
    var next = nextTiming;
    if (next != null && blue.stream().anyMatch(segment -> segment.id().equals(next.segment()))) {
      nextTiming = null;
    }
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

  // ----- Driving -----

  /** Whether {@code blue} has a finished plan, from anywhere. */
  public boolean hasPlan(AutoSegment blue, Alliance alliance) {
    return finished(blue, alliance) instanceof Ready;
  }

  /** Whether the robot was inside a keepout at the last {@link #update} while driving. */
  public boolean inKeepout() {
    return keepoutViolation;
  }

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

  /** {@link #log(ChassisSpeeds, ChassisSpeeds, ModuleSnapshot)} for a robot that has no wheels. */
  public void log(ChassisSpeeds submitted, ChassisSpeeds measuredFieldSpeeds) {
    log(submitted, measuredFieldSpeeds, null);
  }

  /**
   * Logs what Trailblazer is doing, what it asked for, what was sent instead, and what the robot
   * measured. Call it after sending the command: nothing here changes it.
   *
   * @param submitted the field-relative speeds that were really sent to swerve
   * @param modules the wheels as last measured, or null if they weren't
   */
  public void log(
      ChassisSpeeds submitted,
      ChassisSpeeds measuredFieldSpeeds,
      @Nullable ModuleSnapshot modules) {
    var result = follower.lastResult();
    if (result.status() != loggedStatus) {
      DogLog.log("Trailblazer3/Status", result.status().name());
      loggedStatus = result.status();
    }
    if (result.status() == RuntimeStatus.RUNNING) {
      DogLog.log("Trailblazer3/RequestedFieldSpeeds", result.commandedFieldSpeeds());
      DogLog.log("Trailblazer3/CommandFieldSpeeds", submitted);
      logSpeeds(submitted, measuredFieldSpeeds);
      logPrediction(submitted, measuredFieldSpeeds, modules);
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

  /**
   * Logs the path being driven when it changes. The background thread draws it, so a drawing can
   * arrive after the path it shows was replaced; then it is dropped.
   */
  public void logPlannedPath() {
    var current = drawing();
    if (current == null) {
      if (loggedGeneration != NOT_DRAWN) {
        loggedGeneration = NOT_DRAWN;
        log(NOTHING_DRAWN);
      }
      return;
    }
    if (!current.result().isDone()
        || (current.generation() == loggedGeneration && current.revision() == loggedRevision)) {
      return;
    }
    loggedGeneration = current.generation();
    loggedRevision = current.revision();
    log(current.result().join());
  }

  // ----- Telemetry -----

  /** The robot clock, in seconds. */
  public double nowSeconds() {
    return clock.getAsDouble();
  }

  /** Whether the robot passed the point marked with {@code marker} in this segment. */
  public boolean passedMarker(Enum<?> marker) {
    return follower.passedMarker(requireNonNull(marker));
  }

  /**
   * Starts planning {@code blue} for a robot standing still at {@code start}, unless a plan that
   * can start there is already done or on its way. To drive now, use {@link #driveFrom}.
   */
  public void plan(AutoSegment blue, Alliance alliance, Pose2d start) {
    var key = new Key(blue, alliance);
    var planning = plans.get(key);
    if (planning != null) {
      if (!planning.result().isDone()) {
        return;
      }
      var plan = planning.result().join();
      if ((plan instanceof Ready ready && ready.path().acceptsStart(start))
          || (plan instanceof Failed && planning.live())) {
        return;
      }
    }
    planLive(key, field(blue, alliance), start);
  }

  /** Why planning {@code blue} failed, or null if it has not. */
  public @Nullable String planFailure(AutoSegment blue, Alliance alliance) {
    return finished(blue, alliance) instanceof Failed failed ? failed.reason() : null;
  }

  /** Plans segments one after another, each starting where the one before it ends. */
  public void planInOrder(List<AutoSegment> blue, Alliance alliance, Pose2d start) {
    var nextStart = CompletableFuture.completedFuture(start);
    for (var segment : blue) {
      var key = new Key(segment, alliance);
      var result =
          nextStart.thenApplyAsync(
              pose -> build(field(segment, alliance), alliance, pose), pathThread);
      plans.put(key, new Planning(result, false));
      nextStart =
          result.thenApply(plan ->
              plan instanceof Ready ready
                  ? ready.path().endPose()
                  : field(segment, alliance).endPose());
    }
  }

  // ----- Warm up -----

  /** Where the robot was predicted to go. For telemetry only. */
  public MotionPrediction prediction() {
    return prediction;
  }

  /** Stops following; {@link #update} commands zero until the next drive. */
  public void stop() {
    handOff();
    follower.cancel();
    driving = null;
    entering = null;
  }

  /** When each step of the segment being driven, or driven last, happened. */
  public MotionTiming timing() {
    return timing;
  }

  /** Runs one loop of path following and returns the field-relative speeds to send to swerve. */
  public TickResult update(Pose2d pose, ChassisSpeeds measuredFieldSpeeds) {
    return update(pose, measuredFieldSpeeds, null);
  }

  /**
   * Runs one loop while the robot code aims the robot itself. While {@code headingOverride} is set,
   * Trailblazer drives toward that heading instead of the segment's planned headings, so its speed
   * limits leave room for the turn and its stop waits for that heading. When it is null again, the
   * planned headings resume from where the robot faces.
   */
  public TickResult update(
      Pose2d pose, ChassisSpeeds measuredFieldSpeeds, @Nullable Rotation2d headingOverride) {
    if (!Objects.equals(headingOverride, loggedHeadingOverride)) {
      DogLog.log(
          "Trailblazer3/HeadingOverride",
          headingOverride == null ? Double.NaN : headingOverride.getDegrees());
      loggedHeadingOverride = headingOverride;
    }
    double now = clock.getAsDouble();
    followPathOnceReady(pose, measuredFieldSpeeds);
    var result = follower.update(now, pose, measuredFieldSpeeds, headingOverride);
    lastPose = pose;
    lastUpdate = now;
    if (result.status() == RuntimeStatus.IDLE) {
      prediction.reset();
    } else {
      timing.observe(follower, now, pose, measuredFieldSpeeds, this::logTiming);
    }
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
  private Plan build(AutoSegment segment, Alliance alliance, Pose2d start) {
    try {
      var path = follower.plan(segment, start);
      return new Ready(path, path.clips(fields.get(alliance)));
    } catch (RuntimeException exception) {
      var reason = segment.id() + ": " + exception;
      DriverStation.reportWarning("Trailblazer3 " + reason, false);
      return new Failed(reason);
    }
  }

  /** The drawing of the path being driven, still being made or done, or null if there is none. */
  private @Nullable Drawn drawing() {
    var ready = driving;
    if (ready == null) {
      return null;
    }
    long generation = follower.pathGeneration();
    int revision = follower.headingRevision();
    var current = drawn;
    if (current == null || current.generation() != generation || current.revision() != revision) {
      if (current != null) {
        current.result().cancel(false);
      }
      if (revision == 0) {
        // The plan was drawn when it was built.
        current =
            new Drawn(
                generation,
                revision,
                CompletableFuture.completedFuture(ready.path().drawing(ready.clips())));
      } else {
        var draw = follower.drawing();
        var field = fields.get(drivingAlliance);
        current =
            new Drawn(
                generation,
                revision,
                CompletableFuture.supplyAsync(() -> draw.apply(field), pathThread));
      }
      drawn = current;
    }
    return current;
  }

  /** Starts turning the robot's velocity toward the first point, and plans the path from there. */
  private void enter(Key key, Pose2d pose, ChassisSpeeds fieldSpeeds) {
    var start = follower.enter(field(key.blue(), key.alliance()), pose, fieldSpeeds);
    planLive(key, start.segment(), start.pose());
    entering = key;
    driving = null;
    drivingAlliance = key.alliance();
  }

  private AutoSegment field(AutoSegment blue, Alliance alliance) {
    return blue.forAlliance(alliance, fields.get(Alliance.Blue).field());
  }

  private @Nullable Plan finished(AutoSegment blue, Alliance alliance) {
    var planning = plans.get(new Key(blue, alliance));
    return planning == null ? null : planning.result().getNow(null);
  }

  /** Switches from entering a segment to following its path, once it is planned and in reach. */
  private void followPathOnceReady(Pose2d pose, ChassisSpeeds fieldSpeeds) {
    var key = entering;
    if (key == null || !Follower.canStart(pose, fieldSpeeds)) {
      return;
    }
    var plan = finished(key.blue(), key.alliance());
    if (plan instanceof Failed) {
      stop();
    } else if (plan instanceof Ready ready) {
      if (timing.mark(MotionTiming.Event.PLAN_READY, clock.getAsDouble())) {
        logTiming(MotionTiming.Event.PLAN_READY);
      }
      if (follower.entering()) {
        return;
      }
      if (follower.canJoin(ready.path(), pose)) {
        entering = null;
        follower.activate(ready.path());
        driving = ready;
      } else {
        // Something pushed the robot off, so start over from how it moves now.
        enter(key, pose, fieldSpeeds);
      }
    }
  }

  private void handOff() {
    if (follower.lastResult().status() != RuntimeStatus.IDLE) {
      if (timing.mark(MotionTiming.Event.HANDOFF, clock.getAsDouble())) {
        logTiming(MotionTiming.Event.HANDOFF);
      }
    }
  }

  /** Whether the robot has started on {@code blue}'s path and isn't finished with it. */
  private boolean isFollowing(AutoSegment blue, Alliance alliance) {
    return driving != null
        && alliance == drivingAlliance
        && driving.equals(finished(blue, alliance))
        && follower.lastResult().status() == RuntimeStatus.RUNNING
        && !follower.isInstalledAndUnstarted(driving.path());
  }

  /** Logs every key once so DogLog sets them up before the first match loop. */
  private void logInitialValues() {
    DogLog.log("Trailblazer3/Status", RuntimeStatus.IDLE.name());
    DogLog.log("Trailblazer3/CommandFieldSpeeds", new ChassisSpeeds());
    logSpeeds(new ChassisSpeeds(), new ChassisSpeeds());
    DogLog.log("Trailblazer3/LimitingFactor", LimitingFactor.NONE.name());
    DogLog.log("Trailblazer3/TargetPose", Pose2d.kZero);
    DogLog.log("Trailblazer3/PlannedTopSpeed", 0.0, "m/s");
    DogLog.log("Trailblazer3/PlannedSpeeds", new double[0]);
    DogLog.log("Trailblazer3/PlannedPath", new Pose2d[0]);
    DogLog.log("Trailblazer3/Diagnostic", "");
    DogLog.log("Trailblazer3/Infeasible", false);
    DogLog.log("Trailblazer3/KeepoutViolation", false);
    DogLog.log("Trailblazer3/Clips", new String[0]);
    DogLog.log("Trailblazer3/HeadingOverride", Double.NaN);
    DogLog.log("Trailblazer3/RequestedFieldSpeeds", new ChassisSpeeds());
    logTimings();
    logPrediction(new ChassisSpeeds(), new ChassisSpeeds(), null);
    prediction.reset();
  }

  private void logPrediction(
      ChassisSpeeds submitted, ChassisSpeeds measured, @Nullable ModuleSnapshot modules) {
    prediction.observe(lastUpdate, lastPose, measured, modules, submitted);
    if (prediction.source() != loggedPredictionSource) {
      loggedPredictionSource = prediction.source();
      DogLog.log("Trailblazer3/Prediction/Source", loggedPredictionSource.name());
    }
    DogLog.log("Trailblazer3/Prediction/Pose", prediction.predictedPose());
    DogLog.log(
        "Trailblazer3/Prediction/WheelError", Math.toDegrees(prediction.misalignment()), "deg");
    DogLog.log("Trailblazer3/Prediction/PositionError", prediction.positionError(), "m");
    DogLog.log(
        "Trailblazer3/Prediction/HeadingError", Math.toDegrees(prediction.headingError()), "deg");
    DogLog.log(
        "Trailblazer3/Prediction/ChassisPositionError", prediction.chassisPositionError(), "m");
    DogLog.log(
        "Trailblazer3/Prediction/ChassisHeadingError",
        Math.toDegrees(prediction.chassisHeadingError()),
        "deg");
  }

  private void logTiming(MotionTiming.Event event) {
    DogLog.log("Trailblazer3/Timing/" + event, timing.seconds(event), "s");
  }

  private void logTimings() {
    DogLog.log("Trailblazer3/Timing/Segment", timing.segment());
    for (var event : MotionTiming.Event.values()) {
      logTiming(event);
    }
  }

  private void planLive(Key key, AutoSegment segment, Pose2d start) {
    plans.put(
        key,
        new Planning(
            CompletableFuture.supplyAsync(() -> build(segment, key.alliance(), start), pathThread),
            true));
  }

  private void practice(Pose2d start) {
    double dt = PERIOD_SECONDS;
    var practice = new Follower(config, dt);
    var field = fields.get(Alliance.Blue);
    var straight = segment("warm-up-straight").point(offset(start, -3.0, 0.0, 0.0)).build();
    var curved =
        segment("warm-up-curved")
            .maxSpeed(3.0)
            .point(offset(start, -1.4, 0.0, 175.0 - start.getRotation().getDegrees()))
            .within(0.25)
            .point(offset(start, -2.2, 0.25, 165.0 - start.getRotation().getDegrees()))
            .build();
    double time = 1.0;
    for (int pass = 0; pass < 10; pass++) {
      Pose2d pose = start;
      // Moving across and away from the first point, so there is a velocity to turn around.
      ChassisSpeeds speeds = new ChassisSpeeds(1.5, 1.0 - 0.2 * pass, 0);
      var segment = pass % 2 == 0 ? straight : curved;
      var path = practice.plan(practice.enter(segment, start, speeds));
      path.clips(field);
      for (int i = 0; i < 150; i++) {
        if (practice.canJoin(path, pose)) {
          practice.activate(path);
          practice.sampledPathPoses(Follower.PATH_LOG_SPACING);
        }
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
}
