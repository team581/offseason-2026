package com.team581.trailblazer3.preview;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.PathClipCheck;
import com.team581.trailblazer3.math.DrivetrainLimits;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.PathBuilder;
import com.team581.trailblazer3.preview.PreviewRunner.RobotProfile;
import com.team581.trailblazer3.preview.PreviewSchema.AppliedDisturbanceEntry;
import com.team581.trailblazer3.preview.PreviewSchema.ClipEntry;
import com.team581.trailblazer3.preview.PreviewSchema.DiagnosticEntry;
import com.team581.trailblazer3.preview.PreviewSchema.DisturbanceEvent;
import com.team581.trailblazer3.preview.PreviewSchema.HeadingArrivalEntry;
import com.team581.trailblazer3.preview.PreviewSchema.MathPieceEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PassedMarkerEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PoseEntry;
import com.team581.trailblazer3.preview.PreviewSchema.ReplannedPathEntry;
import com.team581.trailblazer3.preview.PreviewSchema.SampledMathPose;
import com.team581.trailblazer3.preview.PreviewSchema.StateSpanEntry;
import com.team581.trailblazer3.preview.PreviewSchema.TrajectorySample;
import com.team581.trailblazer3.preview.PreviewSchema.WaypointEntry;
import com.team581.trailblazer3.preview.SourceSpanAnalyzer.WaypointSpan;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import java.util.ArrayList;
import java.util.EnumMap;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Map;
import java.util.Set;
import org.jspecify.annotations.Nullable;

/**
 * One preview run: the simulated drivetrain, scripted disturbances, and everything recorded for the
 * {@link PreviewSchema.PreviewResult}. Autonomous routines and auto align drive it the same way:
 * {@link #beginSegment} when a path is installed, {@link #tick} and {@link #advance} once per loop,
 * and {@link #endSegment} when the path is done or replaced.
 */
final class PreviewSim {
  private final class ActiveSegment {
    final AutoSegment segment;
    final int index;
    final SegmentSource source;
    final PathBuilder.Path path;
    final Follower follower;
    final double maxSpeed;
    final DrivetrainLimits limits;
    final double[] closestPass;
    final Set<Enum<?>> recordedMarkers = new LinkedHashSet<>();
    final Set<String> seenDiagnostics = new LinkedHashSet<>();
    long lastRecordedGeneration;
    double elapsed;
    final long simStartNs = System.nanoTime();

    ActiveSegment(
        AutoSegment segment,
        int index,
        SegmentSource source,
        PathBuilder.Path path,
        Follower follower) {
      this.segment = segment;
      this.index = index;
      this.source = source;
      this.path = path;
      this.follower = follower;
      limits = DrivetrainLimits.derive(profile.config(), dt, segment.limits());
      maxSpeed = Math.max(0.1, limits.maxSpeed());
      closestPass = new double[segment.goals().size()];
      for (int g = 0; g < closestPass.length; g++) {
        closestPass[g] =
            pose.getTranslation().getDistance(segment.goals().get(g).pose().getTranslation());
      }
      lastRecordedGeneration = follower.pathGeneration();
    }

    @Nullable Integer goalLine(int goalIndex) {
      var lines = source.goalLines();
      return goalIndex >= 0 && goalIndex < lines.size() && lines.get(goalIndex) > 0
          ? lines.get(goalIndex)
          : source.declarationLine();
    }
  }

  /** One stretch of simulated contact with one obstacle. */
  private static final class Contact {
    final String segmentId;
    final int obstacle;
    final Pose2d first;
    final double time;
    final double progress;
    final @Nullable Integer line;
    Pose2d deepest;
    double depth;
    double endProgress;

    Contact(
        String segmentId,
        int obstacle,
        Pose2d first,
        double time,
        double progress,
        double depth,
        @Nullable Integer line) {
      this.segmentId = segmentId;
      this.obstacle = obstacle;
      this.first = first;
      this.time = time;
      this.progress = progress;
      this.line = line;
      deepest = first;
      this.depth = depth;
      endProgress = progress;
    }
  }

  /** A clip on a segment's planned path, with where its segment starts in cumulative progress. */
  private record PlannedClip(
      String segmentId, double offset, PathClipCheck.Clip clip, @Nullable Integer line) {}

  /** Where a segment's goals were authored, for click-to-line and diagnostics. */
  record SegmentSource(List<Integer> goalLines, @Nullable Integer declarationLine) {
    static final SegmentSource NONE = new SegmentSource(ImmutableList.of(), null);
  }

  private static final TickResult IDLE =
      new TickResult(
          new ChassisSpeeds(),
          TickResult.RuntimeStatus.IDLE,
          false,
          LimitingFactor.NONE,
          -1,
          0.0,
          "");

  private static Translation2d resolveVector(double x, double y, String frame, Rotation2d heading) {
    var vec = new Translation2d(x, y);
    return "ROBOT".equalsIgnoreCase(frame) ? vec.rotateBy(heading) : vec;
  }

  final RobotProfile profile;
  final FieldClearance clearance;
  final double dt;
  private final boolean recording;
  private final Runnable checkCancelled;
  private final SwervePlant plant;

  private final List<WaypointSpan> waypointSpans;
  final List<DiagnosticEntry> diagnostics;
  private final List<DisturbanceEvent> disturbances;
  private final boolean[] eventStarted;
  private final boolean[] eventFinished;
  private final Pose2d[] eventBeforePose;
  private final double[] pushFieldDx;
  private final double[] pushFieldDy;
  private final double[] pushFieldDThetaDeg;
  private final double[] pushFieldDvx;
  private final double[] pushFieldDvy;

  private final double[] pushFieldDOmegaDeg;
  final List<AppliedDisturbanceEntry> appliedDisturbances = new ArrayList<>();
  final List<ReplannedPathEntry> replannedPaths = new ArrayList<>();
  final List<MathPieceEntry> mathPieces = new ArrayList<>();
  final List<Double> mathAnchors = new ArrayList<>();
  final List<SampledMathPose> sampledMathPoses = new ArrayList<>();
  final List<WaypointEntry> waypoints = new ArrayList<>();
  final List<TrajectorySample> trajectory = new ArrayList<>();
  final List<PassedMarkerEntry> passedMarkers = new ArrayList<>();
  final List<HeadingArrivalEntry> headingArrivals = new ArrayList<>();
  final List<StateSpanEntry> stateSpans = new ArrayList<>();
  final List<ClipEntry> clips = new ArrayList<>();
  private final List<PlannedClip> plannedClips = new ArrayList<>();
  private final List<Contact> contacts = new ArrayList<>();
  private final Map<Integer, Contact> openContacts = new HashMap<>();
  final EnumMap<LimitingFactor, Integer> limiterCounts = new EnumMap<>(LimitingFactor.class);
  int relatchCount;
  int moduleAuditFailures;
  double minClearanceMeters = Double.POSITIVE_INFINITY;
  double maxCrossTrackErrorMeters;
  double minSlowdownRatio = 1.0;
  double cumulativeLength;
  double planMs;

  double simMs;
  double simTime;
  Pose2d pose;
  ChassisSpeeds speeds = new ChassisSpeeds();
  private boolean hadStartOffset;
  private int globalWaypointIndex;
  private @Nullable ActiveSegment active;
  private int segmentsBegun;
  private String state = "";

  private double stateStart;

  /**
   * @param recording false skips everything but the plant and disturbances, for cheap sweeps
   */
  PreviewSim(
      RobotProfile profile,
      FieldClearance clearance,
      double dt,
      Pose2d start,
      List<DisturbanceEvent> disturbances,
      List<DiagnosticEntry> diagnostics,
      String sourceText,
      boolean recording,
      Runnable checkCancelled,
      ModuleStart moduleStart) {
    this.profile = profile;
    this.clearance = clearance;
    this.dt = dt;
    this.pose = start;
    this.disturbances = disturbances.stream().filter(DisturbanceEvent::enabled).toList();
    this.diagnostics = diagnostics;
    this.recording = recording;
    this.checkCancelled = checkCancelled;
    this.waypointSpans =
        recording ? SourceSpanAnalyzer.waypointSpans(sourceText) : ImmutableList.of();
    // Trailblazer plans and follows with profile.config(); the robot moves like simConfig.
    plant = new SwervePlant(profile.simConfig(), dt);
    plant.seed(moduleStart);
    speeds = plant.fieldSpeeds(start.getRotation());
    int n = this.disturbances.size();
    eventStarted = new boolean[n];
    eventFinished = new boolean[n];
    eventBeforePose = new Pose2d[n];
    pushFieldDx = new double[n];
    pushFieldDy = new double[n];
    pushFieldDThetaDeg = new double[n];
    pushFieldDvx = new double[n];
    pushFieldDvy = new double[n];
    pushFieldDOmegaDeg = new double[n];
  }

  /** Returns whether any push changed the robot's speed this loop. */
  private boolean applyPushes(double tickStart, double tickEnd) {
    boolean pushed = false;
    for (int d = 0; d < disturbances.size(); d++) {
      DisturbanceEvent ev = disturbances.get(d);
      if (!"PUSH".equalsIgnoreCase(ev.kind()) || eventFinished[d]) {
        continue;
      }
      double pushStart = Math.max(0.0, ev.timestampSeconds());
      double pushDuration = Math.max(dt, ev.durationSeconds());
      double pushEnd = pushStart + pushDuration;
      double overlap = Math.max(0.0, Math.min(tickEnd, pushEnd) - Math.max(tickStart, pushStart));
      if (overlap <= 1e-9) {
        continue;
      }
      if (!eventStarted[d]) {
        eventStarted[d] = true;
        eventBeforePose[d] = pose;
        Translation2d deltaPos =
            resolveVector(ev.dxMeters(), ev.dyMeters(), ev.frame(), pose.getRotation());
        Translation2d deltaVel =
            resolveVector(
                ev.dvxMetersPerSec(), ev.dvyMetersPerSec(), ev.frame(), pose.getRotation());
        pushFieldDx[d] = deltaPos.getX();
        pushFieldDy[d] = deltaPos.getY();
        pushFieldDThetaDeg[d] = ev.dThetaDegrees();
        pushFieldDvx[d] = deltaVel.getX();
        pushFieldDvy[d] = deltaVel.getY();
        pushFieldDOmegaDeg[d] = ev.dOmegaDegreesPerSec();
      }
      double frac = overlap / pushDuration;
      pushed = true;
      speeds =
          new ChassisSpeeds(
              speeds.vxMetersPerSecond + frac * pushFieldDvx[d],
              speeds.vyMetersPerSecond + frac * pushFieldDvy[d],
              speeds.omegaRadiansPerSecond + frac * Math.toRadians(pushFieldDOmegaDeg[d]));
      pose =
          new Pose2d(
              pose.getX() + frac * pushFieldDx[d],
              pose.getY() + frac * pushFieldDy[d],
              pose.getRotation().plus(Rotation2d.fromDegrees(frac * pushFieldDThetaDeg[d])));
      if (tickEnd >= pushEnd - 1e-9) {
        eventFinished[d] = true;
        recordPush(ev.id(), pushStart, pushEnd, d);
      }
    }
    return pushed;
  }

  private void applyVisionJumps() {
    for (int d = 0; d < disturbances.size(); d++) {
      DisturbanceEvent ev = disturbances.get(d);
      if (!"VISION_JUMP".equalsIgnoreCase(ev.kind()) || eventFinished[d]) {
        continue;
      }
      if (simTime + 1e-9 < ev.timestampSeconds()) {
        continue;
      }
      eventStarted[d] = true;
      eventFinished[d] = true;
      Pose2d before = pose;
      Translation2d deltaPos =
          resolveVector(ev.dxMeters(), ev.dyMeters(), ev.frame(), before.getRotation());
      Rotation2d dTheta = Rotation2d.fromDegrees(ev.dThetaDegrees());
      pose =
          new Pose2d(
              before.getX() + deltaPos.getX(),
              before.getY() + deltaPos.getY(),
              before.getRotation().plus(dTheta));
      // Physical swerve modules keep their robot-relative wheel vectors across a pose snap, so
      // their field-relative velocity rotates with the new estimated heading until lagged
      // closed-loop commands steer them back.
      if (Math.abs(ev.dThetaDegrees()) > 1e-9) {
        Translation2d rotatedVel =
            new Translation2d(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond).rotateBy(dTheta);
        speeds =
            new ChassisSpeeds(rotatedVel.getX(), rotatedVel.getY(), speeds.omegaRadiansPerSecond);
      }
      if (recording) {
        appliedDisturbances.add(
            new AppliedDisturbanceEntry(
                ev.id(),
                "VISION_JUMP",
                PreviewSchema.round6(simTime),
                PreviewSchema.round6(simTime),
                PreviewRunner.toPoseEntry(before),
                PreviewRunner.toPoseEntry(pose),
                PreviewSchema.round6(deltaPos.getX()),
                PreviewSchema.round6(deltaPos.getY()),
                PreviewSchema.round6(ev.dThetaDegrees()),
                0.0,
                0.0,
                0.0));
      }
    }
  }

  /** Planned clips first, then simulated contact that no planned clip explains. */
  private void buildClips() {
    clips.clear();
    int n = 0;
    for (var planned : plannedClips) {
      var clip = planned.clip();
      double start = planned.offset() + clip.startProgress();
      Double time = null;
      double best = Double.POSITIVE_INFINITY;
      for (var sample : trajectory) {
        if (sample.segmentId().equals(planned.segmentId())
            && Math.abs(sample.progressMeters() - start) < best) {
          best = Math.abs(sample.progressMeters() - start);
          time = sample.timestampSeconds();
        }
      }
      clips.add(
          new ClipEntry(
              "clip-" + n++,
              "PLANNED",
              planned.segmentId(),
              clip.obstacleId(),
              clip.obstacleLabel(),
              clip.cause().name(),
              (clip.cause() == PathClipCheck.Cause.TURN ? "Turn clips " : "Path clips ")
                  + clip.obstacleLabel(),
              PreviewRunner.toPoseEntry(clip.firstContact()),
              PreviewRunner.toPoseEntry(clip.deepest()),
              PreviewSchema.round6(clip.depthMeters()),
              PreviewSchema.round6(start),
              PreviewSchema.round6(planned.offset() + clip.endProgress()),
              clip.goalIndex(),
              planned.line(),
              time,
              false));
      diagnostics.add(
          new DiagnosticEntry(
              "ERROR",
              "PATH_CLIP",
              clips.get(clips.size() - 1).label(),
              planned.segmentId(),
              "goal-" + clip.goalIndex(),
              time,
              planned.line()));
    }
    for (var contact : contacts) {
      String id = obstacleId(contact.obstacle);
      boolean explained =
          plannedClips.stream()
              .anyMatch(planned ->
                  planned.segmentId().equals(contact.segmentId)
                      && planned.clip().obstacle() == contact.obstacle
                      && contact.progress <= planned.offset() + planned.clip().endProgress() + 0.3
                      && contact.endProgress
                          >= planned.offset() + planned.clip().startProgress() - 0.3);
      if (explained) {
        continue;
      }
      String label = id.replace('-', ' ');
      clips.add(
          new ClipEntry(
              "clip-" + n++,
              "SIMULATED",
              contact.segmentId,
              id,
              label,
              null,
              "Robot hits " + label,
              PreviewRunner.toPoseEntry(contact.first),
              PreviewRunner.toPoseEntry(contact.deepest),
              PreviewSchema.round6(contact.depth),
              PreviewSchema.round6(contact.progress),
              PreviewSchema.round6(contact.endProgress),
              null,
              contact.line,
              PreviewSchema.round6(contact.time),
              hasDisturbances()));
    }
  }

  private void closeContacts() {
    contacts.addAll(openContacts.values());
    openContacts.clear();
  }

  private void closeState() {
    if (recording && !state.isEmpty() && simTime > stateStart) {
      stateSpans.add(
          new StateSpanEntry(
              state, PreviewSchema.round6(stateStart), PreviewSchema.round6(simTime)));
    }
  }

  private String obstacleId(int obstacle) {
    return obstacle == PathClipCheck.FIELD_WALL ? "field-wall" : clearance.name(obstacle);
  }

  /** Tracks simulated contact with each obstacle, one stretch at a time. */
  private void recordContacts(String segmentId, double progress, @Nullable Integer line) {
    double cos = pose.getRotation().getCos();
    double sin = pose.getRotation().getSin();
    for (int k = PathClipCheck.FIELD_WALL; k < clearance.keepouts().size(); k++) {
      double c =
          k == PathClipCheck.FIELD_WALL
              ? clearance.wallClearance(pose.getX(), pose.getY(), cos, sin)
              : clearance.keepoutClearance(k, pose.getX(), pose.getY(), cos, sin);
      var open = openContacts.get(k);
      if (c < 0) {
        if (open == null) {
          openContacts.put(k, new Contact(segmentId, k, pose, simTime, progress, -c, line));
        } else {
          open.endProgress = progress;
          if (-c > open.depth) {
            open.depth = -c;
            open.deepest = pose;
          }
        }
      } else if (open != null) {
        contacts.add(openContacts.remove(k));
      }
    }
  }

  private void recordPush(String id, double start, double end, int d) {
    if (!recording) {
      return;
    }
    appliedDisturbances.add(
        new AppliedDisturbanceEntry(
            id,
            "PUSH",
            PreviewSchema.round6(start),
            PreviewSchema.round6(end),
            PreviewRunner.toPoseEntry(eventBeforePose[d]),
            PreviewRunner.toPoseEntry(pose),
            PreviewSchema.round6(pushFieldDx[d]),
            PreviewSchema.round6(pushFieldDy[d]),
            PreviewSchema.round6(pushFieldDThetaDeg[d]),
            PreviewSchema.round6(pushFieldDvx[d]),
            PreviewSchema.round6(pushFieldDvy[d]),
            PreviewSchema.round6(pushFieldDOmegaDeg[d])));
  }

  /** Moves the plant one loop toward {@code command}, then applies pushes and advances time. */
  void advance(ChassisSpeeds command) {
    plant.step(command, pose.getRotation());
    speeds = plant.fieldSpeeds(pose.getRotation());
    pose =
        new Pose2d(
            pose.getX() + speeds.vxMetersPerSecond * dt,
            pose.getY() + speeds.vyMetersPerSecond * dt,
            pose.getRotation().plus(Rotation2d.fromRadians(speeds.omegaRadiansPerSecond * dt)));
    if (applyPushes(simTime, simTime + dt)) {
      plant.match(speeds, pose.getRotation());
    }
    simTime += dt;
    if (active != null) {
      active.elapsed += dt;
    }
  }

  /** Applies START_OFFSET disturbances to the start pose and speeds. */
  void applyStartOffsets() {
    for (int d = 0; d < disturbances.size(); d++) {
      DisturbanceEvent ev = disturbances.get(d);
      if (!"START_OFFSET".equalsIgnoreCase(ev.kind())) {
        continue;
      }
      eventStarted[d] = true;
      eventFinished[d] = true;
      hadStartOffset = true;
      Pose2d before = pose;
      Translation2d deltaPos =
          resolveVector(ev.dxMeters(), ev.dyMeters(), ev.frame(), before.getRotation());
      Translation2d deltaVel =
          resolveVector(
              ev.dvxMetersPerSec(), ev.dvyMetersPerSec(), ev.frame(), before.getRotation());
      pose =
          new Pose2d(
              before.getX() + deltaPos.getX(),
              before.getY() + deltaPos.getY(),
              before.getRotation().plus(Rotation2d.fromDegrees(ev.dThetaDegrees())));
      speeds =
          new ChassisSpeeds(
              speeds.vxMetersPerSecond + deltaVel.getX(),
              speeds.vyMetersPerSecond + deltaVel.getY(),
              speeds.omegaRadiansPerSecond + Math.toRadians(ev.dOmegaDegreesPerSec()));
      plant.match(speeds, pose.getRotation());
      if (recording) {
        appliedDisturbances.add(
            new AppliedDisturbanceEntry(
                ev.id(),
                "START_OFFSET",
                0.0,
                0.0,
                PreviewRunner.toPoseEntry(before),
                PreviewRunner.toPoseEntry(pose),
                PreviewSchema.round6(deltaPos.getX()),
                PreviewSchema.round6(deltaPos.getY()),
                PreviewSchema.round6(ev.dThetaDegrees()),
                PreviewSchema.round6(deltaVel.getX()),
                PreviewSchema.round6(deltaVel.getY()),
                PreviewSchema.round6(ev.dOmegaDegreesPerSec())));
      }
    }
  }

  /**
   * Records the planned path of a segment {@code follower} just installed from {@code pathStart}.
   *
   * @return false if the path could not be built (a PATH_BUILD_ERROR diagnostic is recorded)
   */
  boolean beginSegment(
      AutoSegment segment, int index, SegmentSource source, Pose2d pathStart, Follower follower) {
    long planStart = System.nanoTime();
    PathBuilder.Path builtPath;
    try {
      builtPath =
          PathBuilder.build(
              pathStart.getTranslation(),
              segment.goals(),
              profile.config().carpet().maxBrakingDeceleration());
    } catch (RuntimeException ex) {
      diagnostics.add(
          new DiagnosticEntry(
              "ERROR",
              "PATH_BUILD_ERROR",
              ex.getMessage() != null ? ex.getMessage() : "PathBuilder failed",
              segment.id(),
              null,
              null,
              source.declarationLine()));
      return false;
    }
    active = new ActiveSegment(segment, index, source, builtPath, follower);
    if (!recording) {
      return true;
    }
    try {
      for (var clip : follower.plan(segment, pathStart).clips(clearance)) {
        plannedClips.add(
            new PlannedClip(
                segment.id(), cumulativeLength, clip, active.goalLine(clip.goalIndex())));
      }
    } catch (RuntimeException ex) {
      // The follower reports the same failure when it builds the path.
    }

    String segId = segment.id();
    for (String warning : builtPath.warnings()) {
      String code = warning;
      String targetGoal = null;
      int spaceIdx = warning.indexOf(' ');
      if (spaceIdx > 0) {
        code = warning.substring(0, spaceIdx);
        targetGoal = warning.substring(spaceIdx + 1).trim();
      }
      Integer line = source.declarationLine();
      if (targetGoal != null && targetGoal.startsWith("goal-")) {
        try {
          line = active.goalLine(Integer.parseInt(targetGoal.substring("goal-".length())));
        } catch (NumberFormatException ignored) {
          // Keep the declaration line.
        }
      }
      diagnostics.add(new DiagnosticEntry("WARNING", code, warning, segId, targetGoal, null, line));
    }

    for (PathBuilder.Piece piece : builtPath.pieces()) {
      mathPieces.add(
          new MathPieceEntry(
              segId,
              piece.sharpness() != 0
                  ? "SPIRAL"
                  : (Math.abs(piece.curvature()) < 1e-9 ? "LINE" : "ARC"),
              PreviewSchema.round6(cumulativeLength + piece.start()),
              PreviewSchema.round6(piece.length()),
              PreviewSchema.round6(piece.entry().getX()),
              PreviewSchema.round6(piece.entry().getY()),
              PreviewSchema.round6(piece.direction().getX()),
              PreviewSchema.round6(piece.direction().getY()),
              PreviewSchema.round6(piece.curvature()),
              PreviewSchema.round6(piece.sharpness())));
    }
    for (Double anchor : builtPath.anchors()) {
      mathAnchors.add(PreviewSchema.round6(cumulativeLength + anchor));
    }

    Pose2d[] sampled = Follower.sampleSegmentPoses(pathStart, builtPath, segment.goals(), 0.05);
    int sampleCount = sampled.length;
    for (int i = 0; i < sampleCount; i++) {
      if (segmentsBegun > 0 && i == 0 && !sampledMathPoses.isEmpty()) {
        continue;
      }
      double localS = sampleCount > 1 ? (builtPath.length() * i) / (sampleCount - 1) : 0.0;
      Pose2d p = sampled[i];
      sampledMathPoses.add(
          new SampledMathPose(
              segId,
              PreviewSchema.round6(cumulativeLength + localS),
              PreviewSchema.round6(p.getX()),
              PreviewSchema.round6(p.getY()),
              PreviewSchema.round6(p.getRotation().getRadians()),
              PreviewSchema.round6(p.getRotation().getDegrees()),
              PreviewSchema.round6(builtPath.curvatureAt(localS))));
    }
    segmentsBegun++;
    planMs += (System.nanoTime() - planStart) / 1_000_000.0;
    return true;
  }

  /** Finishes the active segment: timeout warning, open pushes, heading arrivals, and waypoints. */
  void endSegment() {
    var current = active;
    if (current == null) {
      return;
    }
    active = null;
    String segId = current.segment.id();
    closeContacts();
    if (!disturbances.isEmpty() && !current.follower.atGoal()) {
      diagnostics.add(
          new DiagnosticEntry(
              "WARNING",
              "SEGMENT_TIMEOUT",
              "SEGMENT_TIMEOUT @ " + "%.2fs".formatted(simTime),
              segId,
              null,
              PreviewSchema.round6(simTime),
              current.source.declarationLine()));
    }
    for (int d = 0; d < disturbances.size(); d++) {
      if (eventStarted[d] && !eventFinished[d]) {
        DisturbanceEvent ev = disturbances.get(d);
        eventFinished[d] = true;
        recordPush(ev.id(), Math.max(0.0, ev.timestampSeconds()), simTime, d);
      }
    }
    if (!recording) {
      return;
    }

    for (Follower.HeadingArrival arrival : current.follower.headingArrivals()) {
      headingArrivals.add(
          new HeadingArrivalEntry(
              segId,
              arrival.goalIndex(),
              PreviewSchema.round6(arrival.errorRadians()),
              PreviewSchema.round6(Math.toDegrees(arrival.errorRadians())),
              arrival.withinTolerance()));
      if (!arrival.withinTolerance()) {
        String goalRef = "goal-" + arrival.goalIndex();
        diagnostics.add(
            new DiagnosticEntry(
                "WARNING",
                "HEADING_TOLERANCE_MISS",
                "HEADING_TOLERANCE_MISS " + goalRef,
                segId,
                goalRef,
                null,
                current.goalLine(arrival.goalIndex())));
      }
    }

    var goals = current.segment.goals();
    var goalLines = current.source.goalLines();
    for (int g = 0; g < goals.size(); g++) {
      int line = g < goalLines.size() ? goalLines.get(g) : -1;
      waypoints.add(
          PreviewRunner.buildWaypointEntry(
              globalWaypointIndex++,
              segId,
              current.index,
              g,
              goals.get(g),
              current.path,
              current.closestPass[g],
              SourceSpanAnalyzer.findWaypointSpan(waypointSpans, line)));
    }
    cumulativeLength += current.path.length();
    simMs += (System.nanoTime() - current.simStartNs) / 1_000_000.0;
  }

  /** Closes the open state span. */
  void finish() {
    closeState();
    state = "";
    closeContacts();
    buildClips();
  }

  boolean hasActiveSegment() {
    return active != null;
  }

  boolean hasDisturbances() {
    return !disturbances.isEmpty();
  }

  /** Seconds since the active segment began, or 0 if there is none. */
  double segmentElapsed() {
    return active != null ? active.elapsed : 0.0;
  }

  /** Starts a timeline state span, closing the previous one. */
  void setState(String newState) {
    if (newState.equals(state)) {
      return;
    }
    closeState();
    state = newState;
    stateStart = simTime;
  }

  /** Starts the run already moving, with the wheels turned and rolling to match. */
  void startMoving(ChassisSpeeds fieldSpeeds) {
    speeds = fieldSpeeds;
    plant.match(fieldSpeeds, pose.getRotation());
  }

  /**
   * Runs one loop: vision jumps, the follower (or a zero command when no segment is active), and
   * the recorded sample. {@code idleSegmentId}/{@code idleSegmentIndex} label samples with no
   * active segment.
   */
  TickResult tick(String idleSegmentId, int idleSegmentIndex) {
    checkCancelled.run();
    applyVisionJumps();

    var current = active;
    TickResult tick = current != null ? current.follower.update(simTime, pose, speeds) : IDLE;
    String segId = current != null ? current.segment.id() : idleSegmentId;
    int segIdx = current != null ? current.index : idleSegmentIndex;
    long gen = tick.geometryGeneration();
    if (current != null && gen > current.lastRecordedGeneration) {
      if (current.lastRecordedGeneration >= 1
          || (current.lastRecordedGeneration <= 0 && segmentsBegun <= 1 && hadStartOffset)) {
        if (current.lastRecordedGeneration >= 1) {
          relatchCount++;
        }
        if (recording) {
          Pose2d[] replanSamples = current.follower.sampledPathPoses(0.10);
          List<PoseEntry> replanPoseEntries = new ArrayList<>(replanSamples.length);
          for (Pose2d rp : replanSamples) {
            replanPoseEntries.add(PreviewRunner.toPoseEntry(rp));
          }
          replannedPaths.add(
              new ReplannedPathEntry(segId, gen, PreviewSchema.round6(simTime), replanPoseEntries));
        }
      }
      current.lastRecordedGeneration = gen;
    }
    if (!recording) {
      return tick;
    }

    double clearanceMeters = clearance.clearance(pose);
    if (Double.isFinite(clearanceMeters)) {
      minClearanceMeters = Math.min(minClearanceMeters, clearanceMeters);
    }
    if (current != null) {
      recordContacts(segId, cumulativeLength + tick.progress(), current.source.declarationLine());
      if (clearanceMeters < 0 && current.seenDiagnostics.add("KEEPOUT_VIOLATION")) {
        diagnostics.add(
            new DiagnosticEntry(
                "ERROR",
                "KEEPOUT_VIOLATION",
                "KEEPOUT_VIOLATION @ " + "%.2fs".formatted(simTime),
                segId,
                null,
                PreviewSchema.round6(simTime),
                current.source.declarationLine()));
      }
    }
    if (current != null) {
      double crossTrack =
          current.path.project(pose.getTranslation(), 0.0, current.path.length()).distance();
      if (Double.isFinite(crossTrack)) {
        maxCrossTrackErrorMeters = Math.max(maxCrossTrackErrorMeters, crossTrack);
      }
    }

    double maxSpeed = current != null ? current.maxSpeed : 1.0;
    var cmd = tick.commandedFieldSpeeds();
    double cmdSpeed = Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond);
    double achSpeed = Math.hypot(speeds.vxMetersPerSecond, speeds.vyMetersPerSecond);
    double slowdownRatio = MathUtil.clamp(cmdSpeed / maxSpeed, 0.0, 1.0);
    if (tick.status() == TickResult.RuntimeStatus.RUNNING && cmdSpeed > 0.05) {
      minSlowdownRatio = Math.min(minSlowdownRatio, slowdownRatio);
    }
    if (tick.limitingFactor() != LimitingFactor.NONE
        && tick.limitingFactor() != LimitingFactor.TOP_SPEED) {
      limiterCounts.merge(tick.limitingFactor(), 1, Integer::sum);
    }

    var commandedModules = new double[2 * plant.moduleCount()];
    var achievedModules = new double[2 * plant.moduleCount()];
    plant.commanded(cmd, pose.getRotation(), commandedModules);
    plant.states(achievedModules);
    double pace = 1.0 / Math.max(0.15, achSpeed);
    double heatmapNorm = MathUtil.clamp(achSpeed / maxSpeed, 0.0, 1.0);
    trajectory.add(
        new TrajectorySample(
            PreviewSchema.round6(simTime),
            segId,
            segIdx,
            PreviewSchema.round6(pose.getX()),
            PreviewSchema.round6(pose.getY()),
            PreviewSchema.round6(pose.getRotation().getRadians()),
            PreviewSchema.round6(pose.getRotation().getDegrees()),
            PreviewSchema.round6(speeds.vxMetersPerSecond),
            PreviewSchema.round6(speeds.vyMetersPerSecond),
            PreviewSchema.round6(speeds.omegaRadiansPerSecond),
            PreviewSchema.round6(cmd.vxMetersPerSecond),
            PreviewSchema.round6(cmd.vyMetersPerSecond),
            PreviewSchema.round6(cmd.omegaRadiansPerSecond),
            PreviewSchema.round6(cmdSpeed),
            PreviewSchema.round6(achSpeed),
            PreviewSchema.round6(maxSpeed),
            PreviewSchema.round6(slowdownRatio),
            PreviewSchema.round6(pace),
            PreviewSchema.round6(heatmapNorm),
            PreviewSchema.round6(cumulativeLength + tick.progress()),
            tick.limitingFactor().name(),
            tick.status().name(),
            tick.diagnostic(),
            gen,
            PreviewSchema.round6(clearanceMeters),
            PreviewSchema.round6List(commandedModules),
            PreviewSchema.round6List(achievedModules)));

    if (current == null) {
      return tick;
    }
    var goals = current.segment.goals();
    for (int g = 0; g < goals.size(); g++) {
      Goal goal = goals.get(g);
      double d = pose.getTranslation().getDistance(goal.pose().getTranslation());
      if (d < current.closestPass[g]) {
        current.closestPass[g] = d;
      }
      if (goal.marker() != null
          && !current.recordedMarkers.contains(goal.marker())
          && current.follower.passedMarker(goal.marker())) {
        current.recordedMarkers.add(goal.marker());
        passedMarkers.add(
            new PassedMarkerEntry(
                goal.marker().name(),
                segId,
                PreviewSchema.round6(simTime),
                PreviewSchema.round6(cumulativeLength + tick.progress()),
                PreviewSchema.round6(pose.getX()),
                PreviewSchema.round6(pose.getY())));
      }
    }

    Integer declarationLine = current.source.declarationLine();
    if (!tick.diagnostic().isEmpty() && current.seenDiagnostics.add(tick.diagnostic())) {
      String diagCode = tick.diagnostic();
      String sev = "NONFINITE_STATE".equals(diagCode) ? "ERROR" : "WARNING";
      diagnostics.add(
          new DiagnosticEntry(
              sev,
              diagCode,
              diagCode + " @ " + "%.2fs".formatted(simTime),
              segId,
              null,
              PreviewSchema.round6(simTime),
              declarationLine));
    }
    var violation = ModuleAudit.check(current.limits, tick, pose.getRotation().getRadians());
    if (violation != null) {
      moduleAuditFailures++;
      if (current.seenDiagnostics.add("MODULE_LIMIT_EXCEEDED " + violation.limit())) {
        diagnostics.add(
            new DiagnosticEntry(
                "WARNING",
                "MODULE_LIMIT_EXCEEDED",
                "MODULE_LIMIT_EXCEEDED " + violation + " @ " + "%.2fs".formatted(simTime),
                segId,
                null,
                PreviewSchema.round6(simTime),
                declarationLine));
      }
    }
    if (tick.infeasible() && current.seenDiagnostics.add("INFEASIBLE")) {
      diagnostics.add(
          new DiagnosticEntry(
              "WARNING",
              "INFEASIBLE",
              "INFEASIBLE @ " + "%.2fs".formatted(simTime),
              segId,
              null,
              PreviewSchema.round6(simTime),
              declarationLine));
    }
    return tick;
  }
}
