package com.team581.trailblazer3.math;

import static com.google.common.base.Preconditions.checkArgument;
import static com.team581.trailblazer3.math.DrivetrainLimits.responseDelaySeconds;
import static com.team581.trailblazer3.math.DrivetrainLimits.translationResponseSeconds;
import static java.util.Objects.requireNonNull;

import com.google.common.collect.ImmutableList;
import com.google.common.primitives.Doubles;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.TickResult.VelocityStep;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.PathClipCheck;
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
import java.util.function.Function;
import org.jspecify.annotations.Nullable;

/**
 * The per-loop path following math: given a path, the robot's pose, and its speed, works out the
 * next drive command. {@link com.team581.trailblazer3.Trailblazer} is the part robot code talks to.
 */
public final class Follower {
  /**
   * A path as it is logged.
   *
   * @param speeds planned speed at each of {@code poses} when driven from rest, in m/s
   * @param topSpeed fastest the robot may go on this path, in m/s
   * @param clips where {@code poses} make the bumpers touch an obstacle
   */
  public record Drawing(
      ImmutableList<Pose2d> poses,
      ImmutableList<Double> speeds,
      double topSpeed,
      List<PathClipCheck.Clip> clips) {
    private static Drawing of(
        SegmentPath geometry,
        Pose2d[] poses,
        JointReference reference,
        DrivetrainLimits limits,
        List<PathClipCheck.Clip> clips) {
      return new Drawing(
          ImmutableList.copyOf(poses),
          ImmutableList.copyOf(
              Doubles.asList(reference.speeds(geometry.path().length(), poses.length))),
          limits.maxSpeed(),
          clips);
    }
  }

  /** Measured heading error at a through point's heading anchor. */
  public record HeadingArrival(int goalIndex, double errorRadians, boolean withinTolerance) {}

  /**
   * Where to plan a segment's path from after {@link #enter}.
   *
   * @param segment the segment, without going back to points the robot already passed
   */
  public record PathStart(AutoSegment segment, Pose2d pose) {}

  /** Immutable geometry, limits, and visualization for a segment prepared off the control loop. */
  public static final class PlannedPath {
    private final AutoSegment segment;
    private final DrivetrainLimits limits;
    private final SegmentPath geometry;
    private final Pose2d[] samples;
    private final JointReference reference;

    private PlannedPath(
        AutoSegment segment,
        DrivetrainLimits limits,
        SegmentPath geometry,
        JointReference reference) {
      this.reference = reference;
      this.segment = segment;
      this.limits = limits;
      this.geometry = geometry;
      samples = samplePoses(geometry.path(), geometry.heading(), PATH_LOG_SPACING);
    }

    /** Allows small entry offsets. Nearby obstacles don't matter: planning never reads them. */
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
      return distance <= 0.025 && turn <= Math.toRadians(3.0);
    }

    /**
     * Whether a robot at {@code measured} moving at {@code fieldSpeeds} can start on this path. It
     * has to be about where the path starts, and not moving away from it or across it.
     */
    public boolean acceptsStart(Pose2d measured, ChassisSpeeds fieldSpeeds) {
      if (!finite(fieldSpeeds) || !acceptsStart(measured)) {
        return false;
      }
      var velocity = translation(fieldSpeeds);
      if (geometry.path().length() <= 1e-9) {
        return velocity.getNorm() <= START_SPEED_TOLERANCE;
      }
      var sample = geometry.path().sample(0);
      return velocity.dot(sample.tangent()) >= -START_SPEED_TOLERANCE
          && Math.abs(velocity.dot(sample.normal())) <= START_SPEED_TOLERANCE;
    }

    /** Where the robot's bumpers touch {@code field} along this path, if anywhere. */
    public List<PathClipCheck.Clip> clips(FieldClearance field) {
      return PathClipCheck.check(plannedPoses(), field);
    }

    /** This path for the log, with {@code clips} from {@link #clips}. */
    public Drawing drawing(List<PathClipCheck.Clip> clips) {
      return Drawing.of(geometry, samples, reference, limits, clips);
    }

    /** Planned pose at the terminal goal, before any moving-handoff braking extension. */
    public Pose2d endPose() {
      double terminal = geometry.path().anchors().get(segment.goals().size() - 1);
      return new Pose2d(
          geometry.path().sample(terminal).position(),
          Rotation2d.fromRadians(geometry.heading().sample(terminal).angle()));
    }

    /** The heading at every distance along {@link #path}. */
    public HeadingSchedule heading() {
      return geometry.heading();
    }

    public PathBuilder.Path path() {
      return geometry.path();
    }

    /**
     * Planned poses for the clip check: the heading the follower tracks at each point, sampled
     * finely enough that the heading never jumps more than {@link
     * PathClipCheck#HEADING_STEP_RADIANS}, with any turn the robot finishes in place at the end.
     */
    public PathClipCheck.PlannedPoses plannedPoses() {
      return Follower.plannedPoses(geometry);
    }

    /** When the robot plans to be where along this path, starting from rest. */
    public JointReference reference() {
      return reference;
    }

    public Pose2d[] sampledPoses() {
      return samples.clone();
    }

    public AutoSegment segment() {
      return segment;
    }
  }

  private record Barrier(double progress, boolean closed) {}

  private record SegmentPath(Pose2d start, PathBuilder.Path path, HeadingSchedule heading) {}

  public static final double PATH_LOG_SPACING = 0.10;
  private static final double CORRIDOR = 0.30;

  /** A path planned from rest still fits a robot moving this fast across it, in m/s. */
  private static final double START_SPEED_TOLERANCE = 0.30;

  /** How far off its path an entry may finish; the path's own steering covers this much. */
  private static final double ENTRY_TOLERANCE_METERS = 0.12;

  /** This close to where the robot stops, translation holds position, so the turn finishes. */
  private static final double IN_PLACE_METERS = 0.08;

  /** Smooths the aim's turn rate, which is measured from one loop to the next. */
  private static final double AIM_RATE_FILTER_SECONDS = 0.10;

  private static final double DIVERGENCE_DWELL = 0.15;
  private static final double DT_FILTER_ALPHA = 0.20;
  private static final double MAX_TICK_INTERVAL = 0.25;

  private static final TickResult IDLE_RESULT =
      new TickResult(
          new ChassisSpeeds(), RuntimeStatus.IDLE, false, LimitingFactor.NONE, 0, 0.0, "");

  /** Whether the robot's pose and speeds are usable numbers, so a segment can start from them. */
  public static boolean canStart(Pose2d pose, ChassisSpeeds fieldSpeeds) {
    return finite(pose) && finite(fieldSpeeds);
  }

  /** Planned poses every {@code stepMeters} or less along a path, for logs and previews. */
  public static Pose2d[] samplePoses(
      PathBuilder.Path path, HeadingSchedule heading, double stepMeters) {
    checkArgument(Double.isFinite(stepMeters) && stepMeters > 0, "Invalid sample spacing");
    int intervals = Math.max(1, (int) Math.ceil(path.length() / stepMeters));
    var poses = new Pose2d[intervals + 1];
    double[] sample = new double[5];
    for (int i = 0; i <= intervals; i++) {
      double s = path.length() * i / intervals;
      path.sampleInto(s, sample);
      poses[i] =
          new Pose2d(sample[0], sample[1], Rotation2d.fromRadians(heading.sample(s).angle()));
    }
    return poses;
  }

  /** Adds a pose, and enough before it that the heading never jumps far between two poses. */
  private static void addPoses(
      List<Double> progress, List<Double> headings, double s, double heading) {
    double previousS = progress.get(progress.size() - 1);
    double previousHeading = headings.get(headings.size() - 1);
    int pieces =
        (int) Math.ceil(Math.abs(heading - previousHeading) / PathClipCheck.HEADING_STEP_RADIANS);
    for (int j = 1; j < pieces; j++) {
      progress.add(MathUtil.interpolate(previousS, s, (double) j / pieces));
      headings.add(MathUtil.interpolate(previousHeading, heading, (double) j / pieces));
    }
    progress.add(s);
    headings.add(heading);
  }

  private static SegmentPath buildPath(Pose2d pose, List<Goal> goals, DrivetrainLimits limits) {
    var path =
        PathBuilder.build(
            pose.getTranslation(), goals, Math.min(limits.braking(), limits.friction()));
    checkArgument(path.length() <= 100, "Path exceeds profile capacity");
    return new SegmentPath(
        pose, path, HeadingSchedule.build(path, goals, pose.getRotation().getRadians()));
  }

  private static double checkPeriod(double nominalDt) {
    checkArgument(
        Double.isFinite(nominalDt) && nominalDt >= 0.004 && nominalDt <= 0.020,
        "Nominal period must be within 4–20 ms");
    return nominalDt;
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

  private static PathClipCheck.PlannedPoses plannedPoses(SegmentPath geometry) {
    var path = geometry.path();
    var schedule = geometry.heading();
    var progress = new ArrayList<Double>();
    var headings = new ArrayList<Double>();
    progress.add(0.0);
    headings.add(schedule.sample(-1).angle());
    int intervals =
        Math.max(1, (int) Math.ceil(path.length() / PathClipCheck.PROGRESS_STEP_METERS));
    int node = 1;
    for (int i = 0; i <= intervals; i++) {
      double s = path.length() * i / intervals;
      // Turns in place, step by step where they happen.
      for (; node < schedule.nodeCount() && schedule.node(node) <= s; node++) {
        if (schedule.node(node) == schedule.node(node - 1)) {
          addPoses(progress, headings, schedule.node(node), schedule.nodeAngle(node - 1));
          addPoses(progress, headings, schedule.node(node), schedule.nodeAngle(node));
        }
      }
      addPoses(progress, headings, s, schedule.sample(s).angle());
    }
    int n = progress.size();
    double[] p = new double[n];
    double[] x = new double[n];
    double[] y = new double[n];
    double[] h = new double[n];
    double[] scratch = new double[5];
    for (int i = 0; i < n; i++) {
      p[i] = progress.get(i);
      path.sampleInto(p[i], scratch);
      x[i] = scratch[0];
      y[i] = scratch[1];
      h[i] = headings.get(i);
    }
    double[] anchors = path.anchors().stream().mapToDouble(Double::doubleValue).toArray();
    return new PathClipCheck.PlannedPoses(p, x, y, h, anchors);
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
  private DrivetrainLimits limits;
  private boolean[] openedGates = new boolean[0];
  private PathBuilder.Path path;
  private @Nullable SegmentPath installed;
  private @Nullable EntryMotion entry;
  private DrivetrainLimits entryLimits;
  private PlannedPath preparedSegment;
  private int headingRevision;
  private int goalIndex;
  private long generation;
  private double highWater;
  private double dwell;

  private double divergence;
  private long velocitySequence;
  private double lastTime = Double.NaN;
  private double filteredDt;
  private int headingGoalIndex = -1;
  private double headingDwell;
  private double gateWait;
  private final HeadingController turn = new HeadingController();

  /** The heading being turned to: a goal's, or the aim. Checked by gates and the final stop. */
  private double targetHeading;

  private double aim;
  private double aimRate;
  private boolean overridingHeading;
  private HeadingSchedule schedule;
  private int nextHeadingPassage;
  private double previousHeadingProgress;

  private Rotation2d previousMeasuredHeading = Rotation2d.kZero;

  private boolean terminalLatched;
  private boolean stopPositionLatched;
  private boolean stopHeadingLatched;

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

  /** Starts {@code segment}, building its path from the measured pose on the next update. */
  public void activate(AutoSegment segment) {
    install(segment, baseLimits.withCaps(segment.limits()));
  }

  /** Installs a planned path. Check {@link PlannedPath#acceptsStart} first. */
  public void activate(PlannedPath prepared) {
    install(prepared.segment, prepared.limits);
    installPath(prepared.geometry);
    preparedSegment = prepared;
  }

  public boolean atGoal() {
    return result.status() == RuntimeStatus.AT_GOAL;
  }

  public void cancel() {
    goals = ImmutableList.of();
    path = null;
    entry = null;
    preparedSegment = null;
    openedGates = new boolean[0];
    passed.clear();
    previous = null;
    turn.reset();
    lastTime = Double.NaN;
    filteredDt = nominalDt;
    result =
        new TickResult(
            new ChassisSpeeds(), RuntimeStatus.IDLE, false, LimitingFactor.NONE, generation, 0, "");
  }

  /** Whether a robot that finished entering is close enough to {@code prepared} to follow it. */
  public boolean canJoin(PlannedPath prepared, Pose2d pose) {
    if (entry == null || !entry.finished() || !finite(pose)) {
      return false;
    }
    var joined = prepared.path();
    var nearest = joined.project(pose.getTranslation(), 0, joined.length());
    return nearest.sample().position().getDistance(pose.getTranslation())
        <= ENTRY_TOLERANCE_METERS + entry.drift();
  }

  public Optional<Pose2d> currentTargetPose() {
    if (path == null || !turn.started()) {
      return Optional.empty();
    }
    path.sampleInto(highWater, headingSampleScratch);
    return Optional.of(
        new Pose2d(
            headingSampleScratch[0],
            headingSampleScratch[1],
            Rotation2d.fromRadians(turn.angle())));
  }

  /**
   * Draws the path as it is being driven now, for when its headings were planned again. The
   * returned function is slow but safe to run on another thread.
   */
  public Function<FieldClearance, Drawing> drawing() {
    var geometry = requireNonNull(installed);
    var goals = ImmutableList.copyOf(this.goals);
    var limits = this.limits;
    return field ->
        Drawing.of(
            geometry,
            samplePoses(geometry.path(), geometry.heading(), PATH_LOG_SPACING),
            JointReference.time(
                geometry.path(),
                goals,
                geometry.heading(),
                limits,
                new VelocityProfiler.Workspace()),
            limits,
            PathClipCheck.check(plannedPoses(geometry), field));
  }

  /**
   * Starts driving {@code segment} right away from however the robot is moving, before its path is
   * planned: turns the robot's velocity toward the first point, see {@link EntryMotion}. Starts
   * from the last command, or from {@code measuredFieldSpeeds} after {@link #cancel}.
   *
   * @return where to {@link #plan} the path from; {@link #activate(PlannedPath)} it once it {@link
   *     #canJoin}
   */
  public PathStart enter(
      AutoSegment segment, Pose2d measuredPose, ChassisSpeeds measuredFieldSpeeds) {
    checkArgument(canStart(measuredPose, measuredFieldSpeeds), "Invalid segment start state");
    var from = previous == null ? measuredFieldSpeeds : previous;
    install(segment, baseLimits.withCaps(segment.limits()));
    turn.reset();
    previous = from;
    entryLimits =
        limits.forTurningAround(segment.limits().maxBraking(), translation(from).getNorm());
    var planned = EntryMotion.plan(measuredPose, from, goals, limits, entryLimits, nominalDt);
    entry = planned;
    return new PathStart(
        new AutoSegment(segment.id(), segment.limits(), planned.goals()), planned.pathStart());
  }

  /** Whether the robot is still turning its velocity toward the first point. */
  public boolean entering() {
    return entry != null && !entry.finished();
  }

  /** Whether the robot is at the last point, within its position tolerance, or past it. */
  public boolean finishReached(Pose2d pose) {
    // A segment can start where it ends, so being there only counts after every other point.
    if (goals.isEmpty() || path == null || goalIndex < goals.size() - 1) {
      return false;
    }
    var terminal = goals.get(goals.size() - 1);
    return result.progress() >= path.anchors().get(goals.size() - 1)
        || pose.getTranslation().getDistance(terminal.pose().getTranslation())
            <= terminal.finishTolerance().positionMeters();
  }

  public ImmutableList<HeadingArrival> headingArrivals() {
    return ImmutableList.copyOf(headingArrivals);
  }

  /** How many times the headings of the path being driven were planned again. */
  public int headingRevision() {
    return headingRevision;
  }

  /** Whether the robot faces the heading it should finish at and turns slowly enough to stop. */
  public boolean headingSettled(Pose2d pose, ChassisSpeeds measuredFieldSpeeds) {
    if (goals.isEmpty() || path == null || goalIndex < goals.size() - 1) {
      return false;
    }
    var tolerance = goals.get(goals.size() - 1).finishTolerance();
    return Math.abs(MathUtil.angleModulus(targetHeading - pose.getRotation().getRadians()))
            <= tolerance.headingRadians()
        && Math.abs(measuredFieldSpeeds.omegaRadiansPerSecond) <= tolerance.angularSpeed();
  }

  /** Whether {@code prepared} is installed and no command for it has gone out yet. */
  public boolean isInstalledAndUnstarted(PlannedPath prepared) {
    return prepared != null && preparedSegment == prepared && result.velocityStep().sequence() == 0;
  }

  /** The command the next one ramps on from, or empty when it starts from the measured speeds. */
  public Optional<ChassisSpeeds> lastCommand() {
    return Optional.ofNullable(previous);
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

  /**
   * Builds the path for {@code segment} from {@code start} and the fastest way to turn along it.
   * Safe to call on another thread; too slow for the robot loop.
   */
  public PlannedPath plan(AutoSegment segment, Pose2d start) {
    checkArgument(finite(start), "Invalid segment start pose");
    var derived = baseLimits.withCaps(segment.limits());
    var geometry = buildPath(start, segment.goals(), derived);
    var fastest =
        JointReference.fastest(geometry.path(), segment.goals(), geometry.heading(), derived);
    return new PlannedPath(
        segment,
        derived,
        new SegmentPath(start, geometry.path(), fastest.heading()),
        fastest.reference());
  }

  /** Builds the path to follow after {@link #enter}. Safe to call on another thread. */
  public PlannedPath plan(PathStart start) {
    return plan(start.segment(), start.pose());
  }

  /** Whether the robot is at the last point and slow enough to stop. */
  public boolean positionSettled(Pose2d pose, ChassisSpeeds measuredFieldSpeeds) {
    if (goals.isEmpty() || path == null || goalIndex < goals.size() - 1) {
      return false;
    }
    var terminal = goals.get(goals.size() - 1);
    var tolerance = terminal.finishTolerance();
    return pose.getTranslation().getDistance(terminal.pose().getTranslation())
            <= tolerance.positionMeters()
        && translation(measuredFieldSpeeds).getNorm() <= tolerance.linearSpeed();
  }

  public Pose2d[] sampledPathPoses(double stepMeters) {
    if (path == null || goals.isEmpty() || !Double.isFinite(stepMeters) || stepMeters <= 0) {
      return new Pose2d[0];
    }
    return preparedSegment != null && headingRevision == 0 && stepMeters == PATH_LOG_SPACING
        ? preparedSegment.sampledPoses()
        : samplePoses(path, schedule, stepMeters);
  }

  /** Runs one loop with the planned headings. */
  public TickResult update(
      double nowSeconds, Pose2d measuredPose, ChassisSpeeds measuredFieldSpeeds) {
    return update(nowSeconds, measuredPose, measuredFieldSpeeds, null);
  }

  /**
   * Runs one loop. While {@code headingOverride} is set, the robot aims for it instead of the
   * planned headings: heading gates and through-point heading checks are skipped, and the stop's
   * heading tolerance is checked against it. When it clears, the planned headings start again from
   * the measured heading.
   */
  public TickResult update(
      double nowSeconds,
      Pose2d measuredPose,
      ChassisSpeeds measuredFieldSpeeds,
      @Nullable Rotation2d headingOverride) {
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
    if (atGoal() && goals.get(goals.size() - 1).passType() == Goal.PassType.STOP) {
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
    boolean overriding = headingOverride != null;
    boolean overrideChanged = overriding != overridingHeading;
    overridingHeading = overriding;
    if (missedTick) {
      dwell = 0;
      headingDwell = 0;
      divergence = 0;
      stopPositionLatched = false;
      stopHeadingLatched = false;
    }

    String diagnostic = missedTick ? "MISSED_TICK_RECOVERY" : "";
    if (entry != null) {
      return enterTick(entry, nowSeconds, measuredPose, measuredFieldSpeeds, headingOverride, dt);
    }
    if (path == null) {
      installPath(buildPath(measuredPose, goals, limits));
      firstTick = true;
    } else if (firstTick) {
      previousMeasuredHeading = measuredPose.getRotation();
    }

    double firstAllowed = goalIndex > 1 ? path.anchors().get(goalIndex - 2) : 0;
    double lastAllowed =
        goalIndex + 1 < goals.size() ? path.anchors().get(goalIndex + 1) : path.length();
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

    double measuredHeading = measuredPose.getRotation().getRadians();
    double headingProgress = Math.max(projected.progress(), highWater);
    if (overrideChanged && !overriding && !firstTick) {
      // The aim let go: spread the headings still ahead over the rest of the path from here. What
      // the abandoned headings would have reached by now doesn't matter.
      schedule =
          HeadingSchedule.build(
              path, goals, Math.min(headingProgress, path.length()), measuredHeading);
      installed = new SegmentPath(measuredPose, path, schedule);
      headingRevision++;
      profilerWorkspace.prepare(path, schedule, limits);
      headingGoalIndex = -1;
    }
    if (firstTick || reseed || overrideChanged) {
      double near;
      if (overriding) {
        near = headingOverride.getRadians();
      } else if (firstTick || overrideChanged || !turn.started()) {
        // Before any turn in place at the start, so a directed turn goes the way it says.
        near = schedule.nodeAngle(0);
      } else {
        near = turn.angle();
      }
      turn.startFrom(
          near + MathUtil.angleModulus(measuredHeading - near), previous.omegaRadiansPerSecond);
      stopHeadingLatched = false;
    }

    Barrier barrier;
    if (headingOverride != null) {
      barrier = new Barrier(path.length(), false);
      double next =
          firstTick || reseed || overrideChanged
              ? headingOverride.getRadians()
              : aim + MathUtil.angleModulus(headingOverride.getRadians() - aim);
      double moved = overrideChanged || firstTick || reseed ? 0 : (next - aim) / dt;
      aimRate =
          firstTick || reseed || overrideChanged
              ? 0
              : aimRate
                  + dt
                      / (AIM_RATE_FILTER_SECONDS + dt)
                      * (MathUtil.clamp(moved, -limits.maxOmega(), limits.maxOmega()) - aimRate);
      aim = next;
      targetHeading = next;
    } else {
      barrier = headingBarrier(measuredPose, measuredFieldSpeeds, projected, dt);
    }
    if (gateWait == -1.0) {
      gateWait = 0.0;
      if (diagnostic.isEmpty()) {
        diagnostic = "HARD_GATE_BYPASSED";
      }
    }
    double progressBeforeBarrier = Math.min(projected.progress(), barrier.progress());
    highWater = Math.max(highWater, progressBeforeBarrier);
    if (recordHeadingArrivals(
            progressBeforeBarrier, measuredPose.getRotation(), barrier, !overriding)
        && diagnostic.isEmpty()) {
      diagnostic = "HEADING_TOLERANCE_MISS";
    }

    RuntimeStatus status = atGoal() ? RuntimeStatus.AT_GOAL : RuntimeStatus.RUNNING;
    while (goalIndex < goals.size()) {
      var goal = goals.get(goalIndex);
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

    var terminal = goals.get(goals.size() - 1);
    double progress = projected.progress();
    double along = translation(previous).dot(projected.sample().tangent());
    // A heading over progress never goes backward: after a push back it holds until the robot
    // passes its furthest progress again, so the stretch in between needs no rotation.
    headingProgress = Math.max(progress, highWater);
    if (barrier.progress() - headingProgress <= IN_PLACE_METERS) {
      // Close enough to stop there, so turn to the heading it holds.
      headingProgress = barrier.progress();
    }
    double pathSpeed = Math.max(0, measured.dot(projected.sample().tangent()));
    double lookaheadDt = Math.max(dt, filteredDt);
    double remainingToBarrier = Math.max(0.0, barrier.progress() - progress);
    double brakingSpeed =
        Math.sqrt(2.0 * Math.min(limits.braking(), limits.friction()) * remainingToBarrier);
    double headingBudgetSpeed = Math.min(limits.maxSpeed(), brakingSpeed);

    // Turn first: the speed profile then leaves room for whatever turn is under way.
    double omega =
        turnRate(
            overriding,
            headingProgress,
            pathSpeed,
            along,
            headingBudgetSpeed,
            measuredHeading,
            measuredFieldSpeeds.omegaRadiansPerSecond,
            dt);
    var profile =
        profileTranslation(progress, along, barrier.progress(), overriding, dt, lookaheadDt);
    var tolerance = terminal.finishTolerance();
    boolean stopTerminalWindow =
        terminal.passType() == Goal.PassType.STOP
            && !barrier.closed()
            && goalIndex >= goals.size() - 1
            && path.length() - progress <= Math.max(CORRIDOR, tolerance.positionMeters() + 0.05);
    double headingError = Math.abs(MathUtil.angleModulus(targetHeading - measuredHeading));
    if (stopTerminalWindow && Math.abs(targetHeading - turn.angle()) < Math.PI / 2) {
      stopHeadingLatched =
          headingError <= (stopHeadingLatched ? 1.0 : 0.5) * tolerance.headingRadians()
              || (headingError <= tolerance.headingRadians()
                  && Math.abs(measuredFieldSpeeds.omegaRadiansPerSecond)
                      <= tolerance.angularSpeed());
    } else {
      stopHeadingLatched = false;
    }

    if (stopHeadingLatched) {
      omega =
          MathUtil.clamp(
              0.0,
              previous.omegaRadiansPerSecond - limits.maxAlpha() * dt,
              previous.omegaRadiansPerSecond + limits.maxAlpha() * dt);
      turn.hold(turn.unwrap(measuredHeading));
    }

    // Each loop: the planned turn first, then translation, then heading feedback with whatever each
    // module has left. A planned turn has the rotation share, or the reference's own turn
    // acceleration if that is more. Holding a heading plans no turn, so correcting it never takes
    // the traction the robot brakes with.
    double reserved =
        turn.turning()
            ? Math.max(Math.abs(turn.acceleration()), limits.rotationAccel(headingBudgetSpeed)) * dt
            : 0;
    double plannedOmega =
        MathUtil.clamp(
            omega,
            previous.omegaRadiansPerSecond - reserved,
            previous.omegaRadiansPerSecond + reserved);
    double plannedAlpha = (plannedOmega - previous.omegaRadiansPerSecond) / dt;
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
    var approach = distance > 1e-9 ? error.div(distance) : tangent.tangent();
    double traction =
        limits.tractionAlong(
            approach.getX(),
            approach.getY(),
            plannedAlpha,
            measuredPose.getRotation().getCos(),
            measuredPose.getRotation().getSin(),
            range);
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
              && goalIndex >= goals.size() - 1
              && path.length() - progress <= Math.max(CORRIDOR, tolerance.positionMeters() + 0.05)
              && goalDistance <= tolerance.positionMeters()
              && measured.getNorm() <= tolerance.linearSpeed()
              && velocity.getNorm() <= tolerance.linearSpeed()
              && Math.abs(targetHeading - turn.angle()) < Math.PI / 2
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

  /** One loop of turning the robot's velocity toward the first point. */
  private TickResult enterTick(
      EntryMotion motion,
      double nowSeconds,
      Pose2d pose,
      ChassisSpeeds measured,
      @Nullable Rotation2d headingOverride,
      double dt) {
    var error = motion.position().minus(pose.getTranslation());
    motion.advance(dt);
    var demand =
        motion.velocity().plus(error.div(translationResponseSeconds(limits.lag(), filteredDt)));
    double old = previous.omegaRadiansPerSecond;
    double step = limits.maxAlpha() * dt;
    double turnError =
        (headingOverride == null ? motion.heading() : headingOverride)
            .minus(pose.getRotation())
            .getRadians();
    double omega =
        MathUtil.clamp(
            MathUtil.clamp(
                limits.headingP() * turnError - limits.headingD() * measured.omegaRadiansPerSecond,
                -limits.maxOmega(),
                limits.maxOmega()),
            old - step,
            old + step);
    // Stopping a turn that is under way can't wait for the traction translation leaves over.
    double stopping = MathUtil.clamp(0, old - step, old + step);
    var oldVelocity = translation(previous);
    var limited =
        VectorLimiter.project(
            demand,
            oldVelocity,
            pose.getRotation(),
            old,
            stopping,
            (stopping - old) / dt,
            entryLimits,
            dt,
            limiterWorkspace);
    omega =
        correctHeading(omega, stopping, limited.velocity(), oldVelocity, pose.getRotation(), dt);
    var velocityStep = new VelocityStep(previous, dt, nowSeconds, ++velocitySequence);
    previous = new ChassisSpeeds(limited.velocity().getX(), limited.velocity().getY(), omega);
    result =
        new TickResult(
            previous,
            RuntimeStatus.RUNNING,
            limited.infeasible(),
            limited.infeasible() ? LimitingFactor.INFEASIBLE : limited.limitingFactor(),
            generation,
            0,
            "",
            velocityStep);
    return result;
  }

  private Barrier headingBarrier(
      Pose2d pose, ChassisSpeeds measured, PathBuilder.Projection projection, double dt) {
    double activation = 0;
    var anchors = schedule.anchors();
    for (int i = 0; i < anchors.size(); i++) {
      var anchor = anchors.get(i);
      var plan = anchor.plan();
      boolean hard = plan.gate() == HeadingPlan.GatePolicy.HARD;
      boolean lastGoal = anchor.goal() == goals.size() - 1;
      if (projection.progress() < activation) {
        break;
      }
      if (projection.progress() > anchor.progress()
          && !lastGoal
          && (!hard || openedGates[anchor.goal()])) {
        activation = anchor.progress();
        continue;
      }
      targetHeading = anchor.angle();
      if (anchor.goal() != headingGoalIndex) {
        headingGoalIndex = anchor.goal();
        headingDwell = 0;
        gateWait = 0;
      }
      if (hard) {
        double error =
            Math.abs(MathUtil.angleModulus(targetHeading - pose.getRotation().getRadians()));
        if (openedGates[anchor.goal()]
            && projection.progress() < anchor.progress()
            && error > 2.0 * plan.toleranceRadians()) {
          openedGates[anchor.goal()] = false;
          headingDwell = 0;
        }
        if (!openedGates[anchor.goal()]) {
          double distance =
              pose.getTranslation().getDistance(path.sample(anchor.progress()).position());
          boolean ready =
              distance <= 0.25
                  && error <= plan.toleranceRadians()
                  && Math.abs(measured.omegaRadiansPerSecond) <= plan.angularSpeedTolerance()
                  && Math.abs(targetHeading - turn.angle()) < Math.PI / 2;
          headingDwell = ready ? headingDwell + dt : 0;
          if (ready && headingDwell + 1e-9 >= plan.dwellSeconds()) {
            openedGates[anchor.goal()] = true;
          } else {
            gateWait = distance <= 0.25 ? gateWait + dt : 0;
            if ((projection.progress() > anchor.progress() && distance > 0.25) || gateWait > 3.0) {
              openedGates[anchor.goal()] = true;
              gateWait = -1.0;
            } else {
              return new Barrier(anchor.progress(), true);
            }
          }
        }
      }
      if (projection.progress() <= anchor.progress() || lastGoal) {
        return nextClosedGate(i + 1);
      }
      activation = anchor.progress();
    }
    return new Barrier(path.length(), false);
  }

  private void install(AutoSegment motionPlan, DrivetrainLimits derived) {
    goals = motionPlan.goals();
    limits = derived;
    openedGates = new boolean[goals.size()];
    passed.clear();
    headingArrivals.clear();
    path = null;
    entry = null;
    preparedSegment = null;
    goalIndex = 0;
    highWater = 0;
    dwell = 0;
    divergence = 0;
    lastTime = Double.NaN;
    filteredDt = nominalDt;
    headingGoalIndex = -1;
    headingDwell = 0;
    gateWait = 0;
    terminalLatched = false;
    stopPositionLatched = false;
    stopHeadingLatched = false;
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

  private void installPath(SegmentPath geometry) {
    path = geometry.path();
    schedule = geometry.heading();
    installed = geometry;
    headingRevision = 0;
    goalIndex = 0;
    generation++;
    highWater = 0;
    dwell = 0;
    terminalLatched = false;
    stopPositionLatched = false;
    stopHeadingLatched = false;
    nextHeadingPassage = 0;
    previousHeadingProgress = 0;
    previousMeasuredHeading = geometry.start().getRotation();
    profilerWorkspace.prepare(path, schedule, limits);
  }

  private Barrier nextClosedGate(int from) {
    var anchors = schedule.anchors();
    for (int i = from; i < anchors.size(); i++) {
      var anchor = anchors.get(i);
      if (anchor.plan().gate() == HeadingPlan.GatePolicy.HARD && !openedGates[anchor.goal()]) {
        return new Barrier(anchor.progress(), true);
      }
    }
    return new Barrier(path.length(), false);
  }

  private VelocityProfiler.Result profileTranslation(
      double progress,
      double speed,
      double barrier,
      boolean overriding,
      double dt,
      double lookaheadDt) {
    return VelocityProfiler.profile(
        path,
        goals,
        progress,
        speed,
        barrier,
        overriding ? null : schedule,
        turn,
        limits,
        dt,
        lookaheadDt,
        profilerWorkspace);
  }

  /**
   * Checks the planned through-point headings passed since last loop. With {@code record} false
   * (heading overridden), passes them without checking.
   */
  private boolean recordHeadingArrivals(
      double progress, Rotation2d measured, Barrier barrier, boolean record) {
    boolean missed = false;
    var anchors = schedule.anchors();
    while (nextHeadingPassage < anchors.size()) {
      var passage = anchors.get(nextHeadingPassage);
      if (progress + 1e-9 < passage.progress()
          || (barrier.closed() && barrier.progress() <= passage.progress() + 1e-9)) {
        break;
      }
      nextHeadingPassage++;
      var goal = goals.get(passage.goal());
      // A stop is checked by its finish tolerance once the robot settles, not as it passes.
      if (!record || goal.passType() == Goal.PassType.STOP) {
        continue;
      }
      double advance = progress - previousHeadingProgress;
      var atAnchor =
          advance > 1e-9
              ? previousMeasuredHeading.interpolate(
                  measured, (passage.progress() - previousHeadingProgress) / advance)
              : measured;
      double error = goal.pose().getRotation().minus(atAnchor).getRadians();
      boolean within = Math.abs(error) <= passage.plan().toleranceRadians() + 1e-9;
      headingArrivals.add(new HeadingArrival(passage.goal(), error, within));
      missed |= !within;
    }
    previousHeadingProgress = progress;
    previousMeasuredHeading = measured;
    return missed;
  }

  /** Moves the heading reference one loop along the planned headings or the aim and tracks it. */
  private double turnRate(
      boolean overriding,
      double progress,
      double speed,
      double previousSpeed,
      double budgetSpeed,
      double measuredHeading,
      double measuredOmega,
      double dt) {
    double target = aim;
    double rate = aimRate;
    double acceleration = 0;
    double futureRate = aimRate;
    double rest = aim;
    double restRate = Math.abs(aimRate);
    if (!overriding) {
      double pathAcceleration =
          MathUtil.clamp(
              (previousSpeed - speed) / Math.max(dt, limits.lag()),
              -limits.braking(),
              limits.acceleration(speed));
      double lead = HeadingController.lead(limits, dt);
      double futureSpeed = Math.max(0, speed + lead * pathAcceleration);
      var now = schedule.sample(progress);
      var future = schedule.sample(progress + lead * (speed + futureSpeed) / 2);
      target = now.angle();
      rate = now.slope() * speed;
      acceleration = now.curvature() * speed * speed + now.slope() * pathAcceleration;
      futureRate = future.slope() * futureSpeed;
      rest = schedule.restAngle(progress);
      restRate = schedule.restSlope(progress) * futureSpeed;
    }
    if (turn.knockedOff(measuredHeading)) {
      // Too far off for feedback alone: plan the turn back, so the speed profile leaves room.
      turn.startFrom(turn.unwrap(measuredHeading), measuredOmega);
    }
    turn.advance(
        target,
        rate,
        acceleration,
        limits.rotationSpeed(budgetSpeed),
        limits.rotationAccel(budgetSpeed),
        dt);
    if (turn.catchingUp()) {
      rest = target;
      restRate = Math.abs(rate);
    }
    return turn.command(
        measuredHeading,
        measuredOmega,
        previous.omegaRadiansPerSecond,
        futureRate,
        rest,
        restRate,
        limits,
        dt);
  }
}
