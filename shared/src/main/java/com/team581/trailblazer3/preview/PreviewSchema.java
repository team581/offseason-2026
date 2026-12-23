package com.team581.trailblazer3.preview;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import com.fasterxml.jackson.annotation.JsonIgnoreProperties;
import com.fasterxml.jackson.core.JsonProcessingException;
import com.fasterxml.jackson.databind.JsonNode;
import com.fasterxml.jackson.databind.ObjectMapper;
import com.google.common.collect.ImmutableList;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import org.jspecify.annotations.Nullable;

/**
 * Versioned JSON result schema shared between the warm-JVM stdio worker and the headless Gradle
 * preview runner ({@code ./gradlew previewAuto}).
 */
public final class PreviewSchema {
  /** One named placement of a previewed sequence. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record AlignInstance(String name, PoseEntry pose) {}

  /**
   * Settings for previewing a sequence from anywhere, such as an auto align press: where the robot
   * starts (in the sequence's approach frame, whose +x points from its first point toward its final
   * pose), when its stops release, and how the robot behaves while it plans.
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record AlignOptions(
      double startXMeters,
      double startYMeters,
      double startHeadingDegrees,
      double speedMetersPerSec,
      double speedAngleDegrees,
      double releaseMs,
      double extraComputeMs,
      boolean coldJvm,
      String hold,
      double loopMs,
      boolean sweep,
      String instance,
      boolean others) {
    public static final AlignOptions DEFAULT =
        new AlignOptions(-1.8, 0.7, 0.0, 0.0, 0.0, 450.0, 0.0, false, "ZERO", 20.0, true, "", true);

    public AlignOptions {
      hold = "COAST".equalsIgnoreCase(hold) ? "COAST" : "ZERO";
      instance = instance == null ? "" : instance;
      loopMs = Double.isFinite(loopMs) && loopMs >= 5.0 ? loopMs : 20.0;
    }
  }

  /** Where the robot went driving another placement of the sequence from the same start. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record AlignRun(String instance, List<PointEntry> path, @Nullable Double alignedSeconds) {
    public AlignRun {
      path = List.copyOf(path);
    }
  }

  /** What the start-anywhere preview found for one sequence. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record AlignSummary(
      String target,
      String instance,
      List<AlignInstance> instances,
      boolean waits,
      PoseEntry placement,
      PoseEntry approachFrame,
      PoseEntry start,
      double releaseSeconds,
      int preparations,
      int droppedPlans,
      double planComputeMs,
      @Nullable Double firstActivateSeconds,
      @Nullable Double waitArrivalSeconds,
      @Nullable Double alignedSeconds,
      List<SweepCell> sweep,
      List<AlignRun> others) {
    public AlignSummary {
      requireNonNull(target);
      requireNonNull(instance);
      requireNonNull(placement);
      requireNonNull(approachFrame);
      requireNonNull(start);
      instances = List.copyOf(instances);
      sweep = List.copyOf(sweep);
      others = List.copyOf(others);
    }
  }

  /** Recorded field-space footprint of an applied disturbance event during preview simulation. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record AppliedDisturbanceEntry(
      String id,
      String kind,
      double startTimeSeconds,
      double endTimeSeconds,
      PoseEntry beforePose,
      PoseEntry afterPose,
      double fieldDxMeters,
      double fieldDyMeters,
      double fieldDThetaDegrees,
      double fieldDvxMetersPerSec,
      double fieldDvyMetersPerSec,
      double fieldDOmegaDegreesPerSec) {
    public AppliedDisturbanceEntry {
      requireNonNull(id);
      requireNonNull(kind);
      requireNonNull(beforePose);
      requireNonNull(afterPose);
    }
  }

  /** Build and source identity for reproducibility and cache tracking. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record BuildIdentity(String sourceHash, String classpathHash, long compiledAtEpochMs) {
    public BuildIdentity {
      requireNonNull(sourceHash);
      requireNonNull(classpathHash);
    }
  }

  /**
   * Where the robot's bumpers touch an obstacle. {@code PLANNED}: the planned path does, found by
   * {@link com.team581.trailblazer3.field.PathClipCheck}. {@code SIMULATED}: the simulated robot
   * did, and no planned clip on the same obstacle explains it.
   *
   * @param id stable within one result, for selecting a clip and asking for fixes
   * @param cause {@code TURN} or {@code PATH} for planned clips, null for simulated contact
   * @param label {@code Turn clips blue climb tower}, {@code Path clips ...}, or {@code Robot hits
   *     ...}
   * @param startProgressMeters cumulative path progress at first contact, like sampled math poses
   * @param goalIndex the goal at the end of the leg the clip starts on, within its segment
   * @param line the Java line of that goal, 1-based
   * @param timeSeconds the moment of first contact, or the sim time nearest it for planned clips
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record ClipEntry(
      String id,
      String kind,
      String segmentId,
      String obstacleId,
      String obstacleLabel,
      @Nullable String cause,
      String label,
      PoseEntry firstContact,
      PoseEntry deepest,
      double depthMeters,
      @Nullable Double startProgressMeters,
      @Nullable Double endProgressMeters,
      @Nullable Integer goalIndex,
      @Nullable Integer line,
      @Nullable Double timeSeconds,
      boolean withDisturbances) {
    public ClipEntry {
      requireNonNull(id);
      requireNonNull(kind);
      requireNonNull(segmentId);
      requireNonNull(obstacleId);
      requireNonNull(obstacleLabel);
      requireNonNull(label);
      requireNonNull(firstContact);
      requireNonNull(deepest);
    }
  }

  /** Top-level compile, PathBuilder, or closed-loop runtime diagnostic. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record DiagnosticEntry(
      String severity,
      String code,
      String message,
      @Nullable String segmentId,
      @Nullable String targetGoal,
      @Nullable Double timestampSeconds,
      @Nullable Integer line) {
    public DiagnosticEntry {
      requireNonNull(severity);
      requireNonNull(code);
      requireNonNull(message);
    }
  }

  /** User-authored preview disturbance (push, vision jump, or start pose offset). */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record DisturbanceEvent(
      String id,
      boolean enabled,
      String kind,
      String frame,
      double timestampSeconds,
      double durationSeconds,
      double dxMeters,
      double dyMeters,
      double dThetaDegrees,
      double dvxMetersPerSec,
      double dvyMetersPerSec,
      double dOmegaDegreesPerSec,
      boolean triggerRelatch) {
    public DisturbanceEvent {
      id = id == null ? "" : id;
      kind = kind == null ? "PUSH" : kind;
      frame = frame == null ? "FIELD" : frame;
    }
  }

  /** Measured heading arrival error at a waypoint's heading anchor. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record HeadingArrivalEntry(
      String segmentId,
      int goalIndex,
      double errorRadians,
      double errorDegrees,
      boolean withinTolerance) {
    public HeadingArrivalEntry {
      requireNonNull(segmentId);
    }
  }

  /** A convex keepout polygon in Blue-origin field meters. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record KeepoutPolygon(String id, List<PointEntry> vertices) {
    public KeepoutPolygon {
      requireNonNull(id);
      vertices = List.copyOf(vertices);
    }
  }

  /** Hard obstacle polygons (K_hard) and expanded clearance-margin polygons (K_margin). */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record KeepoutSet(
      double marginMeters, List<KeepoutPolygon> hardPolygons, List<KeepoutPolygon> marginPolygons) {
    public KeepoutSet {
      hardPolygons = List.copyOf(hardPolygons);
      marginPolygons = List.copyOf(marginPolygons);
    }
  }

  /** Analytical PathBuilder manifold (line/arc pieces, goal anchors, and sampled planned poses). */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record MathPathEntry(
      double totalLengthMeters,
      List<MathPieceEntry> pieces,
      List<Double> anchors,
      List<SampledMathPose> sampledPoses) {
    public MathPathEntry {
      pieces = List.copyOf(pieces);
      anchors = List.copyOf(anchors);
      sampledPoses = List.copyOf(sampledPoses);
    }
  }

  /** A single analytical line or circular fillet arc produced by {@code PathBuilder}. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record MathPieceEntry(
      String segmentId,
      String type,
      double startProgress,
      double lengthMeters,
      double entryX,
      double entryY,
      double directionX,
      double directionY,
      double curvature,
      double curvatureRate) {
    public MathPieceEntry {
      requireNonNull(segmentId);
      requireNonNull(type);
    }
  }

  /**
   * What was meant to happen over time, next to what {@link PreviewResult#trajectory} says did.
   *
   * @param wheelStart where the wheels pointed when the preview started, as a {@link ModuleStart}
   *     preset
   * @param wheelsAssumed whether that is a guess: true unless the angles were given
   * @param reference the plan's own timing for a drive that responds at once, including turns in
   *     place
   * @param expected where the robot was expected to be, predicted when each segment started and
   *     never updated
   * @param live where the robot was expected to be at each time, predicted a few loops before
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record MotionEntry(
      String wheelStart,
      boolean wheelsAssumed,
      List<MotionSample> reference,
      List<MotionSample> expected,
      List<MotionSample> live,
      List<SegmentTimingEntry> timings) {
    public MotionEntry {
      requireNonNull(wheelStart);
      reference = List.copyOf(reference);
      expected = List.copyOf(expected);
      live = List.copyOf(live);
      timings = List.copyOf(timings);
    }
  }

  /**
   * One moment of a plan or prediction.
   *
   * @param progressMeters distance along the auto's path, like {@link
   *     TrajectorySample#progressMeters}, or null for live predictions
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record MotionSample(
      String segmentId,
      double timestampSeconds,
      double x,
      double y,
      double headingRadians,
      double speedMetersPerSec,
      double omegaRadiansPerSec,
      @Nullable Double progressMeters) {
    public MotionSample {
      requireNonNull(segmentId);
    }
  }

  /** Recorded passage of an authored goal marker during closed-loop simulation. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record PassedMarkerEntry(
      String marker,
      String segmentId,
      double timestampSeconds,
      double progressMeters,
      double x,
      double y) {
    public PassedMarkerEntry {
      requireNonNull(marker);
      requireNonNull(segmentId);
    }
  }

  /** Execution phase durations in milliseconds. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record PhaseTimings(double compileMs, double planMs, double simMs, double totalMs) {}

  /** 2D point in field meters. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record PointEntry(double x, double y) {}

  /** 2D pose in field meters and radians/degrees. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record PoseEntry(double x, double y, double headingRadians, double headingDegrees) {}

  /** Complete versioned preview payload for a single segment or whole autonomous routine. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record PreviewResult(
      int schemaVersion,
      String autoClass,
      String scope,
      String activeSegmentId,
      List<SegmentDescriptor> segments,
      String robotConfigId,
      String alliance,
      long seed,
      double totalDurationSeconds,
      PhaseTimings phaseTimings,
      BuildIdentity buildIdentity,
      RobotFootprint robotFootprint,
      PoseEntry startPose,
      List<WaypointEntry> waypoints,
      MathPathEntry mathPath,
      KeepoutSet keepouts,
      List<TrajectorySample> trajectory,
      List<PassedMarkerEntry> passedMarkers,
      List<HeadingArrivalEntry> headingArrivals,
      String dominantLimitingFactor,
      double minSlowdownRatio,
      List<DiagnosticEntry> diagnostics,
      List<AppliedDisturbanceEntry> appliedDisturbances,
      List<ReplannedPathEntry> replannedPaths,
      int relatchCount,
      double minClearanceMeters,
      double maxCrossTrackErrorMeters,
      List<StateSpanEntry> stateSpans,
      String field,
      @Nullable AlignSummary align,
      int moduleAuditFailures,
      List<ClipEntry> clips,
      @Nullable MotionEntry motion) {
    public PreviewResult {
      checkArgument(
          schemaVersion == SCHEMA_VERSION,
          "Unsupported schemaVersion %s (expected %s)",
          schemaVersion,
          SCHEMA_VERSION);
      requireNonNull(autoClass);
      requireNonNull(scope);
      requireNonNull(activeSegmentId);
      segments = List.copyOf(segments);
      requireNonNull(robotConfigId);
      requireNonNull(alliance);
      requireNonNull(phaseTimings);
      requireNonNull(buildIdentity);
      requireNonNull(robotFootprint);
      requireNonNull(startPose);
      waypoints = List.copyOf(waypoints);
      requireNonNull(mathPath);
      requireNonNull(keepouts);
      trajectory = List.copyOf(trajectory);
      passedMarkers = List.copyOf(passedMarkers);
      headingArrivals = List.copyOf(headingArrivals);
      requireNonNull(dominantLimitingFactor);
      diagnostics = List.copyOf(diagnostics);
      appliedDisturbances =
          appliedDisturbances == null ? ImmutableList.of() : List.copyOf(appliedDisturbances);
      replannedPaths = replannedPaths == null ? ImmutableList.of() : List.copyOf(replannedPaths);
      stateSpans = stateSpans == null ? ImmutableList.of() : List.copyOf(stateSpans);
      clips = clips == null ? ImmutableList.of() : List.copyOf(clips);
    }
  }

  /** Rebuilt PathBuilder trajectory sampled when Trailblazer relatches mid-segment. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record ReplannedPathEntry(
      String segmentId, long geometryGeneration, double timestampSeconds, List<PoseEntry> poses) {
    public ReplannedPathEntry {
      requireNonNull(segmentId);
      poses = poses == null ? ImmutableList.of() : List.copyOf(poses);
    }
  }

  /**
   * Robot drivebase, measured bumper, and 2026 maximum forward intake extension dimensions in
   * meters. {@code modulePositionsMeters} is {@code [x, y]} per module, forward and left of center,
   * in front left, front right, back left, back right order.
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record RobotFootprint(
      double wheelBaseMeters,
      double trackWidthMeters,
      double halfLengthMeters,
      double halfWidthMeters,
      double bumperLengthMeters,
      double bumperWidthMeters,
      double intakeExtensionMeters,
      double frontIntakeExtentMeters,
      List<List<Double>> modulePositionsMeters) {
    public RobotFootprint {
      modulePositionsMeters =
          modulePositionsMeters == null ? ImmutableList.of() : List.copyOf(modulePositionsMeters);
    }
  }

  /** Sampled pose along the analytical PathBuilder geometry with planned heading. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record SampledMathPose(
      String segmentId,
      double s,
      double x,
      double y,
      double headingRadians,
      double headingDegrees,
      double curvature) {
    public SampledMathPose {
      requireNonNull(segmentId);
    }
  }

  /** Metadata and source spans for one segment in an auto class. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  /*
   * A segment in the previewed file. {@code limits} is "robot maximum" or the speed limits the
   * segment sets, so autos show which segments drive slower on purpose.
   */
  public record SegmentDescriptor(
      String id,
      String fieldName,
      int index,
      int declarationStartLine,
      int declarationEndLine,
      List<SourceSpan> relatedSpans,
      String limits) {
    public SegmentDescriptor {
      requireNonNull(id);
      requireNonNull(fieldName);
      relatedSpans = List.copyOf(relatedSpans);
      limits = limits == null ? "" : limits;
    }

    public SegmentDescriptor(
        String id,
        String fieldName,
        int index,
        int declarationStartLine,
        int declarationEndLine,
        List<SourceSpan> relatedSpans) {
      this(id, fieldName, index, declarationStartLine, declarationEndLine, relatedSpans, "");
    }

    public SegmentDescriptor withLimits(String segmentLimits) {
      return new SegmentDescriptor(
          id,
          fieldName,
          index,
          declarationStartLine,
          declarationEndLine,
          relatedSpans,
          segmentLimits);
    }
  }

  /**
   * When each step of a segment happened, in seconds after it was requested, or null if it did not.
   * Mirrors {@link com.team581.trailblazer3.MotionTiming}.
   *
   * @param requestedAtSeconds when it was requested, on the preview's clock
   * @param plannedSeconds how long the plan itself takes, without settling
   * @param expectedSeconds how long the segment was expected to take once it started driving, or
   *     null if it was not expected to finish
   * @param requestedEndSpeed the speed asked for at the last point, in m/s; 0 to stop there
   * @param expectedEndSpeed how fast the robot was expected to finish, or null if it was not
   *     expected to
   * @param endSpeed how fast it did finish, or null if it did not
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record SegmentTimingEntry(
      String segmentId,
      double requestedAtSeconds,
      @Nullable Double planReadySeconds,
      @Nullable Double firstCommandSeconds,
      @Nullable Double firstMovementSeconds,
      @Nullable Double finishReachedSeconds,
      @Nullable Double positionSettledSeconds,
      @Nullable Double headingSettledSeconds,
      @Nullable Double completedSeconds,
      double plannedSeconds,
      @Nullable Double expectedSeconds,
      double requestedEndSpeed,
      @Nullable Double expectedEndSpeed,
      @Nullable Double endSpeed) {
    public SegmentTimingEntry {
      requireNonNull(segmentId);
    }
  }

  /** 1-based line range in the Java source file associated with a segment, helper, or state. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record SourceSpan(String kind, String name, int startLine, int endLine) {
    public SourceSpan {
      requireNonNull(kind);
      requireNonNull(name);
    }
  }

  /** A stretch of the timeline spent in one state, such as an auto align state. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record StateSpanEntry(String state, double startSeconds, double endSeconds) {
    public StateSpanEntry {
      requireNonNull(state);
    }
  }

  /** Time to align from one start position in the approach frame, or null if it never aligned. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record SweepCell(double x, double y, @Nullable Double alignedSeconds) {}

  /**
   * Timestamped closed-loop simulation sample with speeds, pace heatmap, and slowdown factor.
   * Achieved and commanded {@code vx}, {@code vy}, and {@code omega} are field-relative. {@code
   * commandedModules} and {@code achievedModules} are {@code [angle, speed]} per module in front
   * left, front right, back left, back right order, with robot-relative angles in radians and
   * speeds in m/s signed along the angle.
   */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record TrajectorySample(
      double timestampSeconds,
      String segmentId,
      int segmentIndex,
      double x,
      double y,
      double headingRadians,
      double headingDegrees,
      double vxMetersPerSec,
      double vyMetersPerSec,
      double omegaRadiansPerSec,
      double commandedVxMetersPerSec,
      double commandedVyMetersPerSec,
      double commandedOmegaRadiansPerSec,
      double commandedSpeedMetersPerSec,
      double achievedSpeedMetersPerSec,
      double maxSpeedMetersPerSec,
      double slowdownRatio,
      double paceSecondsPerMeter,
      double heatmapNormalized,
      double progressMeters,
      String limitingFactor,
      String status,
      String diagnostic,
      long geometryGeneration,
      double clearanceMeters,
      List<Double> commandedModules,
      List<Double> achievedModules) {
    public TrajectorySample {
      commandedModules =
          commandedModules == null ? ImmutableList.of() : List.copyOf(commandedModules);
      achievedModules = achievedModules == null ? ImmutableList.of() : List.copyOf(achievedModules);
      requireNonNull(segmentId);
      requireNonNull(limitingFactor);
      requireNonNull(status);
      requireNonNull(diagnostic);
    }
  }

  /** Alliance-transformed waypoint with position, withinMeters radius, heading, and tolerance. */
  @JsonIgnoreProperties(ignoreUnknown = true)
  public record WaypointEntry(
      int index,
      String segmentId,
      int segmentIndex,
      String id,
      String passType,
      double x,
      double y,
      double withinMeters,
      boolean hasHeadingTarget,
      @Nullable Double targetHeadingRadians,
      @Nullable Double targetHeadingDegrees,
      @Nullable Double headingToleranceRadians,
      @Nullable Double headingToleranceDegrees,
      boolean explicitHeadingTolerance,
      String gatePolicy,
      String turnDirection,
      double anchorOffsetMeters,
      @Nullable String marker,
      double closestPassMeters,
      @Nullable Integer sourceLine,
      @Nullable Integer sourceEndLine) {
    public WaypointEntry {
      requireNonNull(segmentId);
      requireNonNull(id);
      requireNonNull(passType);
      requireNonNull(gatePolicy);
      requireNonNull(turnDirection);
    }
  }

  public static final int SCHEMA_VERSION = 3;

  private static final ObjectMapper MAPPER = new ObjectMapper();

  /** Deserializes and validates a {@link PreviewResult} from JSON, rejecting version mismatches. */
  public static PreviewResult fromJson(String json) {
    requireNonNull(json);
    try {
      JsonNode root = MAPPER.readTree(json);
      checkArgument(
          root != null && root.isObject() && root.has("schemaVersion"),
          "Missing schemaVersion in preview payload");
      int version = root.get("schemaVersion").asInt(-1);
      checkArgument(
          version == SCHEMA_VERSION,
          "Unsupported schemaVersion %s (expected %s)",
          version,
          SCHEMA_VERSION);
      return MAPPER.treeToValue(root, PreviewResult.class);
    } catch (IOException e) {
      throw new IllegalArgumentException("Invalid preview JSON payload", e);
    }
  }

  /** Rounds a finite double to 6 decimal places for deterministic cross-runner output. */
  public static double round6(double value) {
    if (!Double.isFinite(value)) {
      return 0.0;
    }
    return Math.round(value * 1_000_000.0) / 1_000_000.0;
  }

  /** {@link #round6} of each value, as a list for the JSON result. */
  public static List<Double> round6List(double[] values) {
    var out = new ArrayList<Double>(values.length);
    for (double value : values) {
      out.add(round6(value));
    }
    return out;
  }

  /** Serializes a {@link PreviewResult} to compact single-line JSON. */
  public static String toJson(PreviewResult result) {
    requireNonNull(result);
    try {
      return MAPPER.writeValueAsString(result);
    } catch (JsonProcessingException e) {
      throw new IllegalStateException("Failed to serialize PreviewResult", e);
    }
  }

  private PreviewSchema() {}
}
