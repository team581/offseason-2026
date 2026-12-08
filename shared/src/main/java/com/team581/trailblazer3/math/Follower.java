package com.team581.trailblazer3.math;

import static com.google.common.base.Preconditions.checkArgument;
import static com.team581.trailblazer3.math.DrivetrainLimits.responseDelaySeconds;
import static com.team581.trailblazer3.math.DrivetrainLimits.translationResponseSeconds;
import static com.team581.trailblazer3.math.HeadingSchedule.turnDelta;
import static java.util.Objects.requireNonNull;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.TickResult.VelocityStep;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.field.FieldClearance;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Optional;
import java.util.Set;
import org.jspecify.annotations.Nullable;

/**
 * The per-loop path following math: given a path, the robot's pose, and its speed, works out the
 * next drive command. {@link com.team581.trailblazer3.Trailblazer} is the part robot code talks to.
 */
public final class Follower {
  /** Measured heading error at a through point's heading anchor. */
  public record HeadingArrival(int goalIndex, double errorRadians, boolean withinTolerance) {}

  /** Immutable geometry, limits, and visualization for a segment prepared off the control loop. */
  public static final class PlannedPath {
    private final AutoSegment segment;
    private final FieldClearance clearance;
    private final DrivetrainLimits limits;
    private final SegmentPath geometry;
    private final Pose2d[] samples;
    private final double entryClearance;
    private final double bumperRadius;

    private PlannedPath(
        AutoSegment segment,
        FieldClearance clearance,
        DrivetrainLimits limits,
        SegmentPath geometry) {
      this.segment = segment;
      this.clearance = clearance;
      this.limits = limits;
      this.geometry = geometry;
      entryClearance = clearance.clearance(geometry.start());
      bumperRadius = Math.hypot(clearance.halfLength(), clearance.halfWidth());
      samples =
          sampleSegmentPoses(
              geometry.start(),
              geometry.path(),
              segment.goals(),
              geometry.turnHold(),
              PATH_LOG_SPACING,
              new double[5]);
    }

    /** Allows small entry offsets only when the original clearance covers the whole pose change. */
    public boolean acceptsStart(Pose2d measured) {
      if (!finite(measured)) {
        return false;
      }
      var start = geometry.start();
      double distance = start.getTranslation().getDistance(measured.getTranslation());
      double turn = Math.abs(measured.getRotation().minus(start.getRotation()).getRadians());
      if (distance <= 1e-9 && turn <= 1e-9) {
        return true;
      }
      return distance <= 0.025
          && turn <= Math.toRadians(3.0)
          && entryClearance >= distance + bumperRadius * turn;
    }

    /** Planned pose at the terminal goal, before any moving-handoff braking extension. */
    public Pose2d endPose() {
      double terminal = geometry.path().anchors().get(segment.goals().size() - 1);
      var heading =
          plannedHeadingAtRadians(
              geometry.start(),
              geometry.path(),
              segment.goals(),
              geometry.turnHold(),
              terminal,
              new double[5]);
      return new Pose2d(
          geometry.path().sample(terminal).position(), Rotation2d.fromRadians(heading));
    }

    public Pose2d[] sampledPoses() {
      return samples.clone();
    }
  }

  private record Barrier(double progress, boolean closed) {}

  private record HeadingPassage(int goal, double progress, HeadingPlan keyframe) {}

  private record SegmentPath(
      Pose2d start,
      PathBuilder.Path path,
      double turnHold,
      List<HeadingSchedule> headings,
      List<HeadingPassage> passages) {}

  public static final double PATH_LOG_SPACING = 0.10;
  private static final double CORRIDOR = 0.30;
  private static final double DIVERGENCE_DWELL = 0.15;
  private static final double DT_FILTER_ALPHA = 0.20;
  private static final double MAX_TICK_INTERVAL = 0.25;

  private static final TickResult IDLE_RESULT =
      new TickResult(
          new ChassisSpeeds(), RuntimeStatus.IDLE, false, LimitingFactor.NONE, 0, 0.0, "");

  /** Samples discrete poses along a path geometry with planned per-goal headings for previews. */
  public static Pose2d[] sampleSegmentPoses(
      Pose2d startPose, PathBuilder.Path geometry, List<Goal> goals, double stepMeters) {
    if (geometry == null
        || goals == null
        || goals.isEmpty()
        || !Double.isFinite(stepMeters)
        || stepMeters <= 0) {
      return new Pose2d[0];
    }
    return sampleSegmentPoses(startPose, geometry, goals, 0.0, stepMeters, new double[5]);
  }

  private static SegmentPath buildPath(
      Pose2d pose,
      List<Goal> goals,
      DrivetrainLimits limits,
      FieldClearance clearance,
      int from,
      double[] sampleScratch) {
    var path =
        PathBuilder.build(
            pose.getTranslation(), goals, Math.min(limits.braking(), limits.friction()), clearance);
    checkArgument(path.length() <= 100, "Path exceeds profile capacity");
    double turnHold = computeInitialTurnHold(pose, path, goals, clearance, sampleScratch);
    var passages = new ArrayList<HeadingPassage>();
    double precedingAnchor = 0;
    double terminal = path.anchors().get(goals.size() - 1);
    for (int i = 0; i < goals.size(); i++) {
      var goal = goals.get(i);
      var keyframe = headingForGoal(goal);
      if (keyframe == null) {
        continue;
      }
      double anchor =
          MathUtil.clamp(
              path.anchors().get(i) + keyframe.offsetMeters(), precedingAnchor, terminal);
      if (HeadingSchedule.applies(goal)) {
        passages.add(new HeadingPassage(from + i, anchor, keyframe));
      }
      precedingAnchor = anchor;
    }
    var headings =
        HeadingSchedule.build(path, goals, pose.getRotation().getRadians(), turnHold, clearance);
    return new SegmentPath(pose, path, turnHold, List.copyOf(headings), List.copyOf(passages));
  }

  private static double checkPeriod(double nominalDt) {
    checkArgument(
        Double.isFinite(nominalDt) && nominalDt >= 0.004 && nominalDt <= 0.020,
        "Nominal period must be within 4–20 ms");
    return nominalDt;
  }

  private static double computeInitialTurnHold(
      Pose2d pose,
      PathBuilder.Path geometry,
      List<Goal> goals,
      FieldClearance clearance,
      double[] sampleScratch) {
    if (clearance == null) {
      return 0.0;
    }
    for (int i = 0; i < goals.size(); i++) {
      var goal = goals.get(i);
      var keyframe = headingForGoal(goal);
      if (keyframe == null) {
        continue;
      }
      if (!(keyframe.target() instanceof HeadingPlan.Target.Fixed fixed)) {
        return 0.0;
      }
      double startHeading = pose.getRotation().getRadians();
      double diff = turnDelta(startHeading, fixed.angle().getRadians(), keyframe.direction());
      if (Math.abs(diff) <= 1e-4) {
        return 0.0;
      }
      double anchor =
          MathUtil.clamp(
              geometry.anchors().get(i) + keyframe.offsetMeters(), 0.0, geometry.length());
      int angleSteps = Math.max(1, (int) Math.ceil(Math.abs(diff) / Math.toRadians(10.0)));
      if (sweepClear(clearance, pose.getX(), pose.getY(), startHeading, diff, angleSteps)) {
        return 0.0;
      }
      for (double s = 0.025; s <= anchor + 1e-9; s += 0.025) {
        double sampleS = Math.min(s, anchor);
        geometry.sampleInto(sampleS, sampleScratch);
        if (sweepClear(
            clearance, sampleScratch[0], sampleScratch[1], startHeading, diff, angleSteps)) {
          return sampleS;
        }
      }
      return 0.0;
    }
    return 0.0;
  }

  private static Translation2d computeTranslationDemand(
      DrivetrainLimits limits,
      double profileSpeed,
      PathBuilder.Sample tangent,
      double centripetalLead,
      double crossTrack,
      double absCrossTrack,
      double excess,
      double baseCrossTrackCap,
      double tau,
      Translation2d error,
      double distance,
      double beta,
      boolean stopPositionLatched,
      double traction) {
    double crossTrackCap =
        excess > 0.0
            ? Math.max(
                baseCrossTrackCap,
                Math.min(
                    limits.maxSpeed(),
                    Math.min(
                        Math.sqrt(2.0 * Math.min(limits.braking(), traction) * absCrossTrack),
                        baseCrossTrackCap + excess / tau)))
            : baseCrossTrackCap;
    double alongScale = excess > 0.0 ? Math.max(0.25, 1.0 - excess) : 1.0;
    var demand =
        tangent
            .tangent()
            .times(profileSpeed * alongScale)
            .plus(
                tangent
                    .normal()
                    .times(
                        MathUtil.clamp(-crossTrack / tau, -crossTrackCap, crossTrackCap)
                            + centripetalLead));
    double terminalSpeed =
        stopPositionLatched
            ? 0.0
            : Math.min(
                limits.maxSpeed(),
                Math.min(
                    Math.sqrt(2 * Math.min(limits.braking(), traction) * distance),
                    distance / tau));
    var terminalDemand =
        distance > 1e-9 && terminalSpeed > 0.0
            ? error.times(terminalSpeed / distance)
            : Translation2d.kZero;
    return demand.times(1 - beta).plus(terminalDemand.times(beta));
  }

  private static boolean finite(ChassisSpeeds speed) {
    return speed != null
        && Double.isFinite(speed.vxMetersPerSecond)
        && Double.isFinite(speed.vyMetersPerSecond)
        && Double.isFinite(speed.omegaRadiansPerSecond);
  }

  private static boolean finite(Pose2d pose) {
    return pose != null
        && Double.isFinite(pose.getX())
        && Double.isFinite(pose.getY())
        && Double.isFinite(pose.getRotation().getRadians());
  }

  private static HeadingPlan headingForGoal(Goal goal) {
    if (goal.heading() != null) {
      return goal.heading();
    }
    return goal.passType() == Goal.PassType.STOP ? HeadingPlan.to(goal.pose().getRotation()) : null;
  }

  private static double plannedHeadingAtRadians(
      Pose2d startPose,
      PathBuilder.Path geometry,
      List<Goal> goals,
      double firstTurnStartProgress,
      double s,
      double[] sampleScratch) {
    double segStart = 0;
    double current = startPose.getRotation().getRadians();
    boolean appliedDelay = false;
    for (int i = 0; i < goals.size(); i++) {
      var goal = goals.get(i);
      var keyframe = headingForGoal(goal);
      if (keyframe == null) {
        continue;
      }
      double anchor =
          MathUtil.clamp(
              geometry.anchors().get(i) + keyframe.offsetMeters(), segStart, geometry.length());
      double turnStart = segStart;
      if (!appliedDelay) {
        appliedDelay = true;
        if (firstTurnStartProgress > segStart) {
          turnStart = Math.min(firstTurnStartProgress, anchor);
        }
      }
      double target = current;
      if (keyframe.target() instanceof HeadingPlan.Target.Fixed fixed) {
        target = fixed.angle().getRadians();
      } else if (keyframe.target() instanceof HeadingPlan.Target.Travel) {
        geometry.sampleInto(s, sampleScratch);
        if (Math.hypot(sampleScratch[2], sampleScratch[3]) > 1e-6) {
          target = Math.atan2(sampleScratch[3], sampleScratch[2]);
        }
      } else if (keyframe.target() instanceof HeadingPlan.Target.Point fixed) {
        geometry.sampleInto(s, sampleScratch);
        double dx = fixed.target().getX() - sampleScratch[0];
        double dy = fixed.target().getY() - sampleScratch[1];
        if (Math.hypot(dx, dy) >= 0.25) {
          target = Math.atan2(dy, dx) - fixed.mechanismOffset().getRadians();
        }
      }
      if (s <= anchor || i == goals.size() - 1) {
        double fraction =
            anchor > turnStart + 1e-9
                ? MathUtil.clamp((s - turnStart) / (anchor - turnStart), 0, 1)
                : (s >= turnStart - 1e-9 ? 1.0 : 0.0);
        double diff = turnDelta(current, target, keyframe.direction());
        return current + fraction * diff;
      }
      current = target;
      segStart = anchor;
    }
    return current;
  }

  private static Pose2d[] sampleSegmentPoses(
      Pose2d startPose,
      PathBuilder.Path geometry,
      List<Goal> goals,
      double firstTurnStartProgress,
      double stepMeters,
      double[] sampleScratch) {
    double pathLength = geometry.length();
    int intervals = Math.max(1, (int) Math.ceil(pathLength / stepMeters));
    Pose2d[] poses = new Pose2d[intervals + 1];
    for (int i = 0; i <= intervals; i++) {
      double s = (pathLength * i) / intervals;
      geometry.sampleInto(s, sampleScratch);
      double px = sampleScratch[0];
      double py = sampleScratch[1];
      double headingRad =
          plannedHeadingAtRadians(
              startPose, geometry, goals, firstTurnStartProgress, s, sampleScratch);
      poses[i] = new Pose2d(px, py, Rotation2d.fromRadians(headingRad));
    }
    return poses;
  }

  private static boolean sweepClear(
      FieldClearance clearance,
      double x,
      double y,
      double startHeading,
      double diff,
      int angleSteps) {
    for (int step = 0; step <= angleSteps; step++) {
      double angle = startHeading + (diff * step) / angleSteps;
      if (clearance.clearance(x, y, Math.cos(angle), Math.sin(angle)) < clearance.margin()) {
        return false;
      }
    }
    return true;
  }

  private static Translation2d translation(ChassisSpeeds speed) {
    return new Translation2d(speed.vxMetersPerSecond, speed.vyMetersPerSecond);
  }

  private final double nominalDt;

  private final DrivetrainLimits baseLimits;
  private final Set<Enum<?>> passed = new LinkedHashSet<>();
  private final VelocityProfiler.Workspace profilerWorkspace = new VelocityProfiler.Workspace();

  private final VectorLimiter.Workspace limiterWorkspace = new VectorLimiter.Workspace();
  private final double[] headingSampleScratch = new double[5];
  private final double[] range = new double[2];
  private final double[] cone = new double[4];
  private final List<HeadingArrival> headingArrivals = new ArrayList<>();
  private List<Goal> goals = ImmutableList.of();
  private Optional<FieldClearance> activeClearance = Optional.empty();
  private DrivetrainLimits limits;
  private List<Goal> activeGoals = ImmutableList.of();
  private boolean[] openedGates = new boolean[0];
  private PathBuilder.Path path;
  private PlannedPath preparedSegment;
  private int remainingGoalStart;
  private int goalIndex;
  private long generation;
  private double highWater;
  private double dwell;

  private double divergence;
  private long velocitySequence;
  private double lastTime = Double.NaN;
  private double launchWait;
  private double filteredDt;
  private int headingGoalIndex = -1;
  private double headingDwell;
  private double gateWait;
  private double targetHeading;
  private double targetDerivative;
  private double referenceAlpha;
  private boolean faceTravel;
  private List<HeadingSchedule> pathHeadings = ImmutableList.of();
  private List<HeadingPassage> headingPassages = ImmutableList.of();
  private int nextHeadingPassage;
  private double previousHeadingProgress;

  private Rotation2d previousMeasuredHeading = Rotation2d.kZero;
  private double turnHoldProgress;
  private double turnHoldHeadingRadians;

  private boolean terminalLatched;
  private boolean stopPositionLatched;
  private boolean stopHeadingLatched;
  private Pose2d rebuildStartPose = Pose2d.kZero;

  private HeadingPlanner.State heading;

  private ChassisSpeeds previous;

  private TickResult result = IDLE_RESULT;

  public Follower(TrailblazerConfig config, double nominalDt) {
    this(DrivetrainLimits.derive(requireNonNull(config), checkPeriod(nominalDt)), nominalDt);
  }

  private Follower(DrivetrainLimits baseLimits, double nominalDt) {
    this.baseLimits = baseLimits;
    this.nominalDt = nominalDt;
    this.filteredDt = nominalDt;
  }

  /**
   * Starts {@code segment}, building its path on the next update. Null clearance skips keepouts.
   */
  public void activate(AutoSegment segment, @Nullable FieldClearance clearance) {
    install(segment, Optional.ofNullable(clearance), baseLimits.withCaps(segment.limits()));
  }

  /** Installs a planned path. Check {@link PlannedPath#acceptsStart} first. */
  public void activate(PlannedPath prepared) {
    install(prepared.segment, Optional.of(prepared.clearance), prepared.limits);
    installPath(prepared.geometry, goals, 0);
    preparedSegment = prepared;
  }

  /**
   * Like {@link #activate(PlannedPath)}, but starts from the measured speed, not the last command.
   */
  public void activateFromMeasured(PlannedPath prepared) {
    cancel();
    activate(prepared);
  }

  public boolean atGoal() {
    return result.status() == RuntimeStatus.AT_GOAL;
  }

  public void cancel() {
    goals = ImmutableList.of();
    path = null;
    preparedSegment = null;
    activeGoals = ImmutableList.of();
    openedGates = new boolean[0];
    passed.clear();
    previous = null;
    heading = null;
    lastTime = Double.NaN;
    filteredDt = nominalDt;
    result =
        new TickResult(
            new ChassisSpeeds(), RuntimeStatus.IDLE, false, LimitingFactor.NONE, generation, 0, "");
  }

  public Optional<Pose2d> currentTargetPose() {
    if (path == null || heading == null) {
      return Optional.empty();
    }
    path.sampleInto(highWater, headingSampleScratch);
    return Optional.of(
        new Pose2d(
            headingSampleScratch[0],
            headingSampleScratch[1],
            Rotation2d.fromRadians(heading.angle())));
  }

  public ImmutableList<HeadingArrival> headingArrivals() {
    return ImmutableList.copyOf(headingArrivals);
  }

  public boolean isStaged(PlannedPath prepared) {
    return prepared != null && preparedSegment == prepared && result.velocityStep().sequence() == 0;
  }

  public TickResult lastResult() {
    return result;
  }

  public boolean passedMarker(Enum<?> marker) {
    return passed.contains(marker);
  }

  public long pathGeneration() {
    return path == null ? -1 : generation;
  }

  /** Builds the path for {@code segment} from {@code start}. Safe to call on another thread. */
  public PlannedPath plan(AutoSegment segment, FieldClearance clearance, Pose2d start) {
    checkArgument(finite(start), "Invalid segment start pose");
    var derived = baseLimits.withCaps(segment.limits());
    var geometry =
        buildPath(start, segment.goals(), derived, requireNonNull(clearance), 0, new double[5]);
    return new PlannedPath(segment, clearance, derived, geometry);
  }

  /** The first command from rest for {@code prepared}, without changing this follower. */
  public TickResult previewLaunch(PlannedPath prepared) {
    var preview = new Follower(baseLimits, nominalDt);
    preview.activate(prepared);
    return preview.update(0.0, prepared.geometry.start(), new ChassisSpeeds());
  }

  public Pose2d[] sampledPathPoses(double stepMeters) {
    if (path == null || activeGoals.isEmpty() || !Double.isFinite(stepMeters) || stepMeters <= 0) {
      return new Pose2d[0];
    }
    return preparedSegment != null && stepMeters == PATH_LOG_SPACING
        ? preparedSegment.sampledPoses()
        : sampleSegmentPoses(
            rebuildStartPose,
            path,
            activeGoals,
            turnHoldProgress,
            stepMeters,
            headingSampleScratch);
  }

  public TickResult update(
      double nowSeconds, Pose2d measuredPose, ChassisSpeeds measuredFieldSpeeds) {
    return update(nowSeconds, measuredPose, measuredFieldSpeeds, null);
  }

  /**
   * Runs one loop. {@code moduleAnglesRadians} are the measured robot-relative wheel directions, in
   * any order; with them a segment that starts from rest waits for the wheels to turn to the launch
   * direction before its references start.
   */
  public TickResult update(
      double nowSeconds,
      Pose2d measuredPose,
      ChassisSpeeds measuredFieldSpeeds,
      double @Nullable [] moduleAnglesRadians) {
    if (goals.isEmpty()) {
      result =
          new TickResult(
              new ChassisSpeeds(),
              RuntimeStatus.IDLE,
              false,
              LimitingFactor.NONE,
              generation,
              0,
              "");
      return result;
    }
    if (atGoal() && activeGoals.get(activeGoals.size() - 1).passType() == Goal.PassType.STOP) {
      return result;
    }
    if (!Double.isFinite(nowSeconds) || !finite(measuredPose) || !finite(measuredFieldSpeeds)) {
      previous = null;
      lastTime = Double.NaN;
      return new TickResult(
          new ChassisSpeeds(),
          RuntimeStatus.RUNNING,
          false,
          LimitingFactor.NONE,
          generation,
          highWater,
          "NONFINITE_STATE");
    }

    boolean firstTick = Double.isNaN(lastTime);
    if (!firstTick && nowSeconds >= lastTime - 1e-4 && nowSeconds - lastTime < 1e-4) {
      return result;
    }
    boolean missedTick =
        !firstTick && (nowSeconds < lastTime - 1e-4 || nowSeconds - lastTime > MAX_TICK_INTERVAL);
    double dt = firstTick || missedTick ? nominalDt : (nowSeconds - lastTime);
    lastTime = nowSeconds;
    if (!firstTick && !missedTick) {
      filteredDt = Math.max(nominalDt, filteredDt + DT_FILTER_ALPHA * (dt - filteredDt));
    }

    boolean reseed = missedTick || previous == null;
    if (reseed) {
      previous = measuredFieldSpeeds;
    }
    if (firstTick || path == null || reseed) {
      double measuredHeading = measuredPose.getRotation().getRadians();
      if (heading != null) {
        measuredHeading =
            heading.angle() + MathUtil.angleModulus(measuredHeading - heading.angle());
      }
      heading = new HeadingPlanner.State(measuredHeading, previous.omegaRadiansPerSecond);
      referenceAlpha = 0.0;
    }
    if (firstTick || path == null) {
      headingGoalIndex = -1;
      targetHeading = heading.angle();
    }
    if (missedTick) {
      dwell = 0;
      headingDwell = 0;
      divergence = 0;
      stopPositionLatched = false;
      stopHeadingLatched = false;
    }

    String diagnostic = missedTick ? "MISSED_TICK_RECOVERY" : "";
    if (path == null) {
      rebuild(measuredPose, remainingGoalStart);
    } else if (firstTick) {
      previousMeasuredHeading = measuredPose.getRotation();
    }

    if (firstTick) {
      launchWait = launchAlignment(moduleAnglesRadians, measuredPose, measuredFieldSpeeds, dt);
    }
    if (launchWait > 1e-9) {
      // The references wait while the wheels turn toward the launch direction, so the robot is not
      // behind them once it moves; the wheels are pointed with a speed just past the steer
      // deadband.
      launchWait -= dt;
      var creep = path.sample(highWater).tangent().times(DrivetrainLimits.STEER_DEADBAND);
      var step = new VelocityStep(previous, dt, nowSeconds, ++velocitySequence);
      previous = new ChassisSpeeds(creep.getX(), creep.getY(), 0);
      result =
          new TickResult(
              previous,
              RuntimeStatus.RUNNING,
              false,
              LimitingFactor.NONE,
              generation,
              highWater,
              diagnostic,
              step);
      return result;
    }

    double firstAllowed = goalIndex > 1 ? path.anchors().get(goalIndex - 2) : 0;
    double lastAllowed =
        goalIndex + 1 < activeGoals.size() ? path.anchors().get(goalIndex + 1) : path.length();
    var projected =
        path.project(
            measuredPose.getTranslation(),
            Math.max(firstAllowed, highWater - 0.60),
            Math.min(lastAllowed, highWater + 1.50));
    var measured = translation(measuredFieldSpeeds);
    divergence = measured.getDistance(translation(previous)) > 1.0 ? divergence + dt : 0;
    if (divergence >= DIVERGENCE_DWELL) {
      previous = measuredFieldSpeeds;
      divergence = 0;
    }

    var barrier = headingBarrier(measuredPose, measuredFieldSpeeds, projected, dt);
    if (gateWait == -1.0) {
      gateWait = 0.0;
      if (diagnostic.isEmpty()) {
        diagnostic = "HARD_GATE_BYPASSED";
      }
    }
    double progressBeforeBarrier = Math.min(projected.progress(), barrier.progress());
    highWater = Math.max(highWater, progressBeforeBarrier);
    if (recordHeadingArrivals(progressBeforeBarrier, measuredPose.getRotation(), barrier)
        && diagnostic.isEmpty()) {
      diagnostic = "HEADING_TOLERANCE_MISS";
    }

    RuntimeStatus status = atGoal() ? RuntimeStatus.AT_GOAL : RuntimeStatus.RUNNING;
    while (goalIndex < activeGoals.size()) {
      var goal = activeGoals.get(goalIndex);
      if (goal.passType() == Goal.PassType.STOP) {
        break;
      }
      if (highWater + 1e-9 < path.anchors().get(goalIndex)
          || (barrier.closed() && path.anchors().get(goalIndex) >= barrier.progress() - 1e-9)) {
        break;
      }
      if (goal.marker() != null) {
        passed.add(goal.marker());
      }
      goalIndex++;
      if (goal.passType() == Goal.PassType.FINISH_THROUGH) {
        status = RuntimeStatus.AT_GOAL;
      }
    }

    var terminal = activeGoals.get(activeGoals.size() - 1);
    double progress = projected.progress();
    double along = translation(previous).dot(projected.sample().tangent());
    var downstreamSpans = collectDownstreamHeadingSpans(progress, barrier.progress());
    // A heading over progress never goes backward: after a push back it holds until the robot
    // passes its furthest progress again, so the stretch in between needs no rotation.
    double headingProgress = Math.max(progress, highWater);
    HeadingSchedule spatial = null;
    for (var section : pathHeadings) {
      if (headingProgress >= section.start()
          && headingProgress < section.end()
          && !barrier.closed()) {
        spatial = section;
        break;
      }
    }
    double lookaheadDt = Math.max(dt, filteredDt);
    var profile =
        profileTranslation(
            progress, along, barrier.progress(), downstreamSpans, spatial != null, dt, lookaheadDt);
    double remainingToBarrier = Math.max(0.0, barrier.progress() - progress);
    double brakingSpeed =
        Math.sqrt(2.0 * Math.min(limits.braking(), limits.friction()) * remainingToBarrier);
    double cappedBrakingSpeed = Math.min(limits.maxSpeed(), brakingSpeed);
    double headingBudgetSpeed = Math.max(profile.speed(), cappedBrakingSpeed);

    var tolerance = terminal.finishTolerance();
    boolean stopTerminalWindow =
        terminal.passType() == Goal.PassType.STOP
            && !barrier.closed()
            && goalIndex >= activeGoals.size() - 1
            && path.length() - progress <= Math.max(CORRIDOR, tolerance.positionMeters() + 0.05);
    double headingError =
        Math.abs(MathUtil.angleModulus(targetHeading - measuredPose.getRotation().getRadians()));
    if (stopTerminalWindow
        && Math.abs(targetDerivative * profile.speed()) <= 1e-3
        && Math.abs(targetHeading - heading.angle()) < Math.PI / 2) {
      stopHeadingLatched =
          headingError <= (stopHeadingLatched ? 1.0 : 0.5) * tolerance.headingRadians()
              || (headingError <= tolerance.headingRadians()
                  && Math.abs(measuredFieldSpeeds.omegaRadiansPerSecond)
                      <= tolerance.angularSpeed());
    } else {
      stopHeadingLatched = false;
    }

    double omega;
    if (stopHeadingLatched) {
      omega =
          MathUtil.clamp(
              0.0,
              previous.omegaRadiansPerSecond - limits.maxAlpha() * dt,
              previous.omegaRadiansPerSecond + limits.maxAlpha() * dt);
      referenceAlpha = 0.0;
      double unwrappedMeasured =
          targetHeading
              + MathUtil.angleModulus(measuredPose.getRotation().getRadians() - targetHeading);
      heading = new HeadingPlanner.State(unwrappedMeasured, 0.0);
    } else if (spatial != null) {
      var turn =
          HeadingPlanner.track(
              spatial,
              headingProgress,
              measured.dot(projected.sample().tangent()),
              along,
              measuredPose,
              measuredFieldSpeeds.omegaRadiansPerSecond,
              previous.omegaRadiansPerSecond,
              limits,
              dt);
      heading = turn.reference();
      referenceAlpha = turn.acceleration();
      omega = turn.command();
    } else {
      var turn =
          HeadingPlanner.step(
              heading,
              targetHeading,
              targetDerivative,
              measuredPose.getRotation().getRadians(),
              measuredFieldSpeeds.omegaRadiansPerSecond,
              previous.omegaRadiansPerSecond,
              profile.speed(),
              headingBudgetSpeed,
              limits,
              dt);
      heading = turn.reference();
      referenceAlpha = turn.acceleration();
      omega = turn.command();
    }

    // Each loop: the planned turn first, then translation, then heading feedback with whatever each
    // module has left. The planned turn is the heading command with its turn acceleration capped at
    // what the profile reserved for turning: the rotation share, or the reference's own turn
    // acceleration for a heading over progress if that is more.
    double reserved =
        Math.max(
                spatial != null ? Math.abs(referenceAlpha) : 0,
                limits.rotationAccel(headingBudgetSpeed))
            * dt;
    double plannedOmega =
        MathUtil.clamp(
            omega,
            previous.omegaRadiansPerSecond - reserved,
            previous.omegaRadiansPerSecond + reserved);
    double plannedAlpha = (plannedOmega - previous.omegaRadiansPerSecond) / dt;
    limits.worstCase(plannedOmega, plannedAlpha, range);
    double traction = range[1];
    var tangent =
        progress <= barrier.progress() ? projected.sample() : path.sample(barrier.progress());
    double tau = translationResponseSeconds(limits.lag(), filteredDt);
    // The drive reaches a commanded speed one response delay late, so command the path's
    // centripetal acceleration that much early (first-order lag inverse: v + delay * a).
    double centripetalLead =
        responseDelaySeconds(limits.lag(), filteredDt)
            * profile.speed()
            * profile.speed()
            * tangent.curvature();
    double baseCrossTrackCap = Math.min(CORRIDOR / tau, 0.30 * limits.maxSpeed());
    double absCrossTrack = Math.abs(projected.crossTrack());
    double excess = Math.max(0.0, absCrossTrack - CORRIDOR);
    var error = path.sample(barrier.progress()).position().minus(measuredPose.getTranslation());
    double distance = error.getNorm();
    double barrierGap = barrier.progress() - progress;
    double goalDistance =
        measuredPose.getTranslation().getDistance(terminal.pose().getTranslation());
    if (stopTerminalWindow) {
      stopPositionLatched =
          goalDistance <= (stopPositionLatched ? 1.0 : 0.5) * tolerance.positionMeters()
              || (goalDistance <= tolerance.positionMeters()
                  && measured.getNorm() <= tolerance.linearSpeed());
    } else {
      stopPositionLatched = false;
    }
    terminalLatched =
        stopPositionLatched
            || (barrierGap <= (terminalLatched ? 0.30 : 0.25)
                && distance <= (terminalLatched ? 0.12 : 0.08));
    double beta =
        terminalLatched || barrierGap <= 0
            ? 1
            : MathUtil.clamp((0.25 - Math.max(barrierGap, distance)) / 0.17, 0, 1);
    var demand =
        computeTranslationDemand(
            limits,
            profile.speed(),
            tangent,
            centripetalLead,
            projected.crossTrack(),
            absCrossTrack,
            excess,
            baseCrossTrackCap,
            tau,
            error,
            distance,
            beta,
            stopPositionLatched,
            traction);

    var oldVelocity = translation(previous);
    var limited =
        VectorLimiter.project(
            demand,
            oldVelocity,
            measuredPose.getRotation(),
            previous.omegaRadiansPerSecond,
            plannedOmega,
            plannedAlpha,
            limits,
            dt,
            limiterWorkspace);
    if (limited.infeasible() && plannedOmega != previous.omegaRadiansPerSecond) {
      // The turn rate change left no wheel speed for translation: hold the turn rate this loop.
      plannedOmega = previous.omegaRadiansPerSecond;
      limited =
          VectorLimiter.project(
              demand,
              oldVelocity,
              measuredPose.getRotation(),
              plannedOmega,
              plannedOmega,
              0,
              limits,
              dt,
              limiterWorkspace);
    }
    omega =
        correctHeading(
            omega, plannedOmega, limited.velocity(), oldVelocity, measuredPose.getRotation(), dt);
    var velocity = limited.velocity();

    if (terminal.passType() == Goal.PassType.STOP) {
      boolean ready =
          !barrier.closed()
              && goalIndex >= activeGoals.size() - 1
              && path.length() - progress <= Math.max(CORRIDOR, tolerance.positionMeters() + 0.05)
              && goalDistance <= tolerance.positionMeters()
              && measured.getNorm() <= tolerance.linearSpeed()
              && velocity.getNorm() <= tolerance.linearSpeed()
              && Math.abs(targetHeading - heading.angle()) < Math.PI / 2
              && headingError <= tolerance.headingRadians()
              && Math.abs(measuredFieldSpeeds.omegaRadiansPerSecond) <= tolerance.angularSpeed()
              && Math.abs(omega) <= tolerance.angularSpeed()
              && !limited.infeasible();
      dwell = ready ? dwell + dt : 0;
      if (ready
          && dwell + 1e-9 >= tolerance.dwellSeconds()
          && oldVelocity.getNorm() <= Math.min(limits.braking(), traction) * dt + 1e-9
          && Math.abs(previous.omegaRadiansPerSecond) <= limits.maxAlpha() * dt + 1e-9) {
        if (terminal.marker() != null) {
          passed.add(terminal.marker());
        }
        status = RuntimeStatus.AT_GOAL;
        velocity = Translation2d.kZero;
        omega = 0;
      }
    }

    if (activeClearance.isPresent()
        && activeClearance.orElseThrow().clearance(measuredPose) < 0.0
        && diagnostic.isEmpty()) {
      diagnostic = "KEEPOUT_VIOLATION";
    }

    var velocityStep = new VelocityStep(previous, dt, nowSeconds, ++velocitySequence);
    previous = new ChassisSpeeds(velocity.getX(), velocity.getY(), omega);
    boolean infeasible = limited.infeasible() || (beta < 1.0 - 1e-6 && profile.infeasible());
    LimitingFactor limiter =
        infeasible
            ? LimitingFactor.INFEASIBLE
            : (limited.limitingFactor() != LimitingFactor.NONE
                ? limited.limitingFactor()
                : profile.limitingFactor());
    result =
        new TickResult(
            previous, status, infeasible, limiter, generation, progress, diagnostic, velocityStep);
    return result;
  }

  private List<RotationBudgetEstimator.HeadingSpan> collectDownstreamHeadingSpans(
      double progress, double barrierProgress) {
    if (path == null || activeGoals.isEmpty()) {
      return ImmutableList.of();
    }
    var spans = new ArrayList<RotationBudgetEstimator.HeadingSpan>();
    boolean appliedDelay = false;
    double spanStart = progress;
    double prevAngle = targetHeading;
    for (int i = goalIndex; i < activeGoals.size(); i++) {
      var goal = activeGoals.get(i);
      var keyframe = headingForGoal(goal);
      if (keyframe == null) {
        continue;
      }
      if (!appliedDelay) {
        appliedDelay = true;
        if (turnHoldProgress > spanStart && headingGoalIndex < 0) {
          spanStart = Math.min(barrierProgress, turnHoldProgress);
        }
      }
      double anchor =
          MathUtil.clamp(
              path.anchors().get(i) + keyframe.offsetMeters(), spanStart, barrierProgress);
      if (remainingGoalStart + i == headingGoalIndex) {
        spanStart = anchor;
        continue;
      }
      double targetAngle = prevAngle;
      if (keyframe.target() instanceof HeadingPlan.Target.Fixed fixed) {
        targetAngle =
            prevAngle + turnDelta(prevAngle, fixed.angle().getRadians(), keyframe.direction());
      } else if (keyframe.target() instanceof HeadingPlan.Target.Travel) {
        var sample = path.sample(anchor);
        if (sample.tangent().getNorm() > 1e-6) {
          targetAngle =
              prevAngle
                  + MathUtil.angleModulus(sample.tangent().getAngle().getRadians() - prevAngle);
        }
      } else if (keyframe.target() instanceof HeadingPlan.Target.Point fixed) {
        var pos = path.sample(anchor).position();
        var delta = fixed.target().minus(pos);
        if (delta.getNorm() >= 0.25) {
          double aim = delta.getAngle().getRadians() - fixed.mechanismOffset().getRadians();
          targetAngle = prevAngle + MathUtil.angleModulus(aim - prevAngle);
        }
      }
      double delta = targetAngle - prevAngle;
      if (!HeadingSchedule.applies(goal) && Math.abs(delta) > 0.01) {
        spans.add(new RotationBudgetEstimator.HeadingSpan(spanStart, anchor, delta));
      }
      prevAngle = targetAngle;
      spanStart = anchor;
    }
    return List.copyOf(spans);
  }

  /**
   * The turn rate closest to {@code wanted} that every module fits with translation fixed at {@code
   * velocity}: each module's traction and wheel speed limits are quadratics in omega, so the
   * allowed rates are an interval. It contains the planned turn whenever translation was feasible.
   */
  private double correctHeading(
      double wanted,
      double plannedOmega,
      Translation2d velocity,
      Translation2d oldVelocity,
      Rotation2d heading,
      double dt) {
    double previousOmega = previous.omegaRadiansPerSecond;
    range[0] = Math.max(-limits.maxOmega(), previousOmega - limits.maxAlpha() * dt);
    range[1] = Math.min(limits.maxOmega(), previousOmega + limits.maxAlpha() * dt);
    double ax = (velocity.getX() - oldVelocity.getX()) / dt;
    double ay = (velocity.getY() - oldVelocity.getY()) / dt;
    double share = limits.inertiaShare() / dt;
    for (int i = 0; i < limits.moduleCount(); i++) {
      double ex = limits.leverX(i, heading.getCos(), heading.getSin());
      double ey = limits.leverY(i, heading.getCos(), heading.getSin());
      DrivetrainLimits.within(
          share * ex,
          share * ey,
          ax - share * previousOmega * ex,
          ay - share * previousOmega * ey,
          limits.friction(),
          range);
      DrivetrainLimits.within(
          ex, ey, velocity.getX(), velocity.getY(), limits.maxWheelSpeed(), range);
      double wheelX = oldVelocity.getX() + previousOmega * ex;
      double wheelY = oldVelocity.getY() + previousOmega * ey;
      double wheel = Math.hypot(wheelX, wheelY);
      if (wheel > 1e-3) {
        double lever = share * (ex * wheelX + ey * wheelY) / wheel;
        DrivetrainLimits.below(
            lever,
            (ax * wheelX + ay * wheelY) / wheel - lever * previousOmega,
            limits.moduleMotor(wheel),
            range);
      }
      if (limits.steerCone(wheelX, wheelY, previousOmega, dt, cone)) {
        for (int side = 0; side < 4; side += 2) {
          DrivetrainLimits.below(
              cone[side] * ex + cone[side + 1] * ey,
              cone[side] * velocity.getX() + cone[side + 1] * velocity.getY(),
              0,
              range);
        }
      }
    }
    if (range[0] > range[1]) {
      return plannedOmega;
    }
    return MathUtil.clamp(wanted, range[0], range[1]);
  }

  private Barrier headingBarrier(
      Pose2d pose, ChassisSpeeds measured, PathBuilder.Projection projection, double dt) {
    double activation = 0;
    double terminal = path.anchors().get(activeGoals.size() - 1);
    targetDerivative = 0;
    faceTravel = false;
    if (turnHoldProgress > 0
        && highWater < turnHoldProgress - 1e-4
        && projection.progress() < turnHoldProgress - 1e-4) {
      targetHeading =
          heading.angle() + MathUtil.angleModulus(turnHoldHeadingRadians - heading.angle());
      headingGoalIndex = -1;
      headingDwell = 0;
      gateWait = 0;
      return nextClosedGate(0, 0, terminal);
    }
    for (int i = 0; i < activeGoals.size(); i++) {
      var goal = activeGoals.get(i);
      var keyframe = headingForGoal(goal);
      if (keyframe == null) {
        continue;
      }
      double anchor =
          MathUtil.clamp(path.anchors().get(i) + keyframe.offsetMeters(), activation, terminal);
      int globalIndex = remainingGoalStart + i;
      if (projection.progress() < activation) {
        break;
      }
      if (projection.progress() > anchor
          && i < activeGoals.size() - 1
          && (keyframe.gate() != HeadingPlan.GatePolicy.HARD || openedGates[globalIndex])) {
        activation = anchor;
        continue;
      }
      var sample = projection.sample();
      boolean entering = globalIndex != headingGoalIndex;
      double raw = entering ? pose.getRotation().getRadians() : targetHeading;
      if (keyframe.target() instanceof HeadingPlan.Target.Fixed fixed) {
        raw = fixed.angle().getRadians();
      } else if (keyframe.target() instanceof HeadingPlan.Target.Travel) {
        faceTravel = true;
        if (sample.tangent().getNorm() > 0) {
          raw = sample.tangent().getAngle().getRadians();
          targetDerivative = sample.curvature();
        }
      } else if (keyframe.target() instanceof HeadingPlan.Target.Point fixed) {
        var delta = fixed.target().minus(sample.position());
        double range = delta.getNorm();
        if (Double.isFinite(range) && range >= 0.25) {
          raw = delta.getAngle().getRadians() - fixed.mechanismOffset().getRadians();
          targetDerivative =
              MathUtil.clamp((range - 0.25) / 0.15, 0, 1)
                  * (-delta.getX() * sample.tangent().getY()
                      + delta.getY() * sample.tangent().getX())
                  / (range * range);
        }
      }
      if (entering) {
        targetHeading = heading.angle() + turnDelta(heading.angle(), raw, keyframe.direction());
        headingGoalIndex = globalIndex;
        headingDwell = 0;
        gateWait = 0;
      } else {
        targetHeading += MathUtil.angleModulus(raw - targetHeading);
      }
      if (keyframe.gate() == HeadingPlan.GatePolicy.HARD) {
        if (openedGates[globalIndex] && projection.progress() < anchor) {
          double dropoutError =
              Math.abs(MathUtil.angleModulus(targetHeading - pose.getRotation().getRadians()));
          if (dropoutError > 2.0 * keyframe.toleranceRadians()) {
            openedGates[globalIndex] = false;
            headingDwell = 0;
          }
        }
        if (!openedGates[globalIndex]) {
          double distance = pose.getTranslation().getDistance(path.sample(anchor).position());
          boolean ready =
              distance <= 0.25
                  && Math.abs(
                          MathUtil.angleModulus(targetHeading - pose.getRotation().getRadians()))
                      <= keyframe.toleranceRadians()
                  && Math.abs(measured.omegaRadiansPerSecond) <= keyframe.angularSpeedTolerance()
                  && Math.abs(targetHeading - heading.angle()) < Math.PI / 2;
          headingDwell = ready ? headingDwell + dt : 0;
          if (ready && headingDwell + 1e-9 >= keyframe.dwellSeconds()) {
            openedGates[globalIndex] = true;
          } else {
            gateWait = distance <= 0.25 ? gateWait + dt : 0;
            if ((projection.progress() > anchor && distance > 0.25) || gateWait > 3.0) {
              openedGates[globalIndex] = true;
              gateWait = -1.0;
            } else {
              return new Barrier(anchor, true);
            }
          }
        }
      }
      if (projection.progress() <= anchor || i == activeGoals.size() - 1) {
        return nextClosedGate(i + 1, anchor, terminal);
      }
      activation = anchor;
    }
    return new Barrier(path.length(), false);
  }

  private void install(
      AutoSegment motionPlan, Optional<FieldClearance> clearance, DrivetrainLimits derived) {
    goals = motionPlan.goals();
    activeClearance = clearance;
    limits = derived;
    activeGoals = goals;
    openedGates = new boolean[activeGoals.size()];
    passed.clear();
    headingArrivals.clear();
    path = null;
    preparedSegment = null;
    remainingGoalStart = 0;
    goalIndex = 0;
    highWater = 0;
    dwell = 0;
    divergence = 0;
    lastTime = Double.NaN;
    filteredDt = nominalDt;
    headingGoalIndex = -1;
    headingDwell = 0;
    gateWait = 0;
    turnHoldProgress = 0;
    turnHoldHeadingRadians = 0;
    terminalLatched = false;
    stopPositionLatched = false;
    stopHeadingLatched = false;
    rebuildStartPose = Pose2d.kZero;
    result =
        new TickResult(
            new ChassisSpeeds(),
            RuntimeStatus.RUNNING,
            false,
            LimitingFactor.NONE,
            generation,
            0,
            "");
  }

  private void installPath(SegmentPath geometry, List<Goal> candidate, int from) {
    remainingGoalStart = from;
    activeGoals = candidate;
    rebuildStartPose = geometry.start();
    path = geometry.path();
    goalIndex = 0;
    generation++;
    highWater = 0;
    dwell = 0;
    terminalLatched = false;
    stopPositionLatched = false;
    stopHeadingLatched = false;
    turnHoldHeadingRadians = rebuildStartPose.getRotation().getRadians();
    turnHoldProgress = geometry.turnHold();
    headingPassages = geometry.passages();
    nextHeadingPassage = 0;
    previousHeadingProgress = 0;
    previousMeasuredHeading = rebuildStartPose.getRotation();
    pathHeadings = geometry.headings();
    profilerWorkspace.prepare(path, pathHeadings, limits);
  }

  /**
   * Seconds the wheels need to turn from their measured directions to the path tangent, modulo
   * 180°, or 0 when the robot is moving, the angles are unknown, or the wheels align within a loop.
   */
  private double launchAlignment(
      double @Nullable [] moduleAngles, Pose2d pose, ChassisSpeeds measured, double dt) {
    if (moduleAngles == null
        || Math.hypot(measured.vxMetersPerSecond, measured.vyMetersPerSecond)
            > DrivetrainLimits.STEER_DEADBAND) {
      return 0;
    }
    double launch =
        path.sample(highWater).tangent().getAngle().getRadians() - pose.getRotation().getRadians();
    double worst = 0;
    for (double angle : moduleAngles) {
      worst = Math.max(worst, Math.abs(Math.IEEEremainder(angle - launch, Math.PI)));
    }
    double wait = worst / limits.steerRate();
    return wait > dt ? wait : 0;
  }

  private Barrier nextClosedGate(int from, double activation, double terminal) {
    for (int i = from; i < activeGoals.size(); i++) {
      var keyframe = activeGoals.get(i).heading();
      if (keyframe == null) {
        continue;
      }
      double anchor =
          MathUtil.clamp(path.anchors().get(i) + keyframe.offsetMeters(), activation, terminal);
      if (keyframe.gate() == HeadingPlan.GatePolicy.HARD && !openedGates[remainingGoalStart + i]) {
        return new Barrier(anchor, true);
      }
      activation = anchor;
    }
    return new Barrier(path.length(), false);
  }

  private VelocityProfiler.Result profileTranslation(
      double progress,
      double speed,
      double barrier,
      List<RotationBudgetEstimator.HeadingSpan> spans,
      boolean scheduled,
      double dt,
      double lookaheadDt) {
    return VelocityProfiler.profile(
        path,
        activeGoals,
        progress,
        speed,
        barrier,
        (node, out) -> {
          RotationBudgetEstimator.estimateInto(
              limits,
              node,
              progress,
              faceTravel ? path.curvatureAt(node) : targetDerivative,
              scheduled ? 0 : heading.velocity(),
              scheduled ? 0 : referenceAlpha,
              scheduled ? 0 : targetHeading - heading.angle(),
              spans,
              out);
        },
        pathHeadings,
        limits,
        dt,
        lookaheadDt,
        profilerWorkspace);
  }

  private void rebuild(Pose2d pose, int from) {
    var candidate = goals.subList(from, goals.size());
    var geometry =
        buildPath(
            pose, candidate, limits, activeClearance.orElse(null), from, headingSampleScratch);
    installPath(geometry, candidate, from);
    preparedSegment = null;
  }

  private boolean recordHeadingArrivals(double progress, Rotation2d measured, Barrier barrier) {
    boolean missed = false;
    while (nextHeadingPassage < headingPassages.size()) {
      var passage = headingPassages.get(nextHeadingPassage);
      if (progress + 1e-9 < passage.progress()
          || (barrier.closed() && barrier.progress() <= passage.progress() + 1e-9)) {
        break;
      }
      double advance = progress - previousHeadingProgress;
      var atAnchor =
          advance > 1e-9
              ? previousMeasuredHeading.interpolate(
                  measured, (passage.progress() - previousHeadingProgress) / advance)
              : measured;
      var fixed = (HeadingPlan.Target.Fixed) passage.keyframe().target();
      double error = fixed.angle().minus(atAnchor).getRadians();
      boolean within = Math.abs(error) <= passage.keyframe().toleranceRadians() + 1e-9;
      headingArrivals.add(new HeadingArrival(passage.goal(), error, within));
      missed |= !within;
      nextHeadingPassage++;
    }
    previousHeadingProgress = progress;
    previousMeasuredHeading = measured;
    return missed;
  }
}
