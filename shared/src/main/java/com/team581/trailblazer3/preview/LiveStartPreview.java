package com.team581.trailblazer3.preview;

import com.google.common.collect.ImmutableList;
import com.google.common.collect.ImmutableMap;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.FieldGeometry;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.Follower.PlannedPath;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewField;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewRunner.RobotProfile;
import com.team581.trailblazer3.preview.PreviewSchema.AlignInstance;
import com.team581.trailblazer3.preview.PreviewSchema.AlignOptions;
import com.team581.trailblazer3.preview.PreviewSchema.AlignRun;
import com.team581.trailblazer3.preview.PreviewSchema.AlignSummary;
import com.team581.trailblazer3.preview.PreviewSchema.DiagnosticEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PointEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.SegmentDescriptor;
import com.team581.trailblazer3.preview.PreviewSchema.SweepCell;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.lang.reflect.Field;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import org.jspecify.annotations.Nullable;

/**
 * Previews a sequence of segments started from anywhere, with the robot still or moving, such as a
 * teleop auto align. Each segment is planned from where the robot will be when its plan is ready,
 * like {@link Trailblazer#plan(AutoSegment, Alliance, Pose2d, ChassisSpeeds)}, and the robot holds
 * at the end of each segment until the stops are released. Uses the real Trailblazer planner and
 * follower.
 *
 * <p>A class is previewed this way when it declares a static {@code List<AutoSegment>} (one
 * sequence) or {@code Map<?, List<AutoSegment>>} (the same sequence placed at each key).
 */
final class LiveStartPreview {
  /** One run of a sequence from one start. */
  private static final class Flow {
    private record Preparation(Pose2d start, double readyAt, Optional<PlannedPath> plan) {}

    final PreviewSim sim;
    final Pose2d frame;
    final Pose2d start;
    int preparations;
    int droppedPlans;
    double computeMs;
    double firstActivate = Double.NaN;
    double waitArrival = Double.NaN;
    double aligned = Double.NaN;
    double maxSeconds = MAX_SECONDS;

    /** When set, collects every other loop's position, for drawing other instances' runs. */
    @Nullable List<PointEntry> track;

    private final List<AutoSegment> segments;
    private final AlignOptions options;
    private final Map<AutoSegment, List<Integer>> capturedLines;
    private final Map<AutoSegment, AutoSegment> authored = new HashMap<>();
    private final @Nullable Integer declarationLine;
    private final Follower follower;
    private final Map<AutoSegment, Preparation> prepared = new HashMap<>();
    private Optional<AutoSegment> active = Optional.empty();

    /** Trailblazer's lead: how many loops the last plan took, so a moving press plans from ahead */
    private int planLoops = 1;

    private String state = PLANNING;
    private boolean firstPreparation = true;
    private double failedAt = Double.NaN;

    Flow(
        Placement placement,
        Alliance alliance,
        FieldGeometry field,
        RobotProfile profile,
        FieldClearance clearance,
        AlignOptions options,
        double startX,
        double startY,
        List<PreviewSchema.DisturbanceEvent> disturbances,
        String sourceText,
        boolean recording,
        Map<AutoSegment, List<Integer>> capturedLines,
        @Nullable Integer declarationLine,
        Runnable checkCancelled,
        ModuleStart moduleStart) {
      segments =
          placement.segments().stream()
              .map(segment -> segment.forAlliance(alliance, field))
              .toList();
      this.options = options;
      this.capturedLines = capturedLines;
      this.declarationLine = declarationLine;
      frame = approachFrame(segments);
      var last = segments.get(segments.size() - 1).goals();
      var finalHeading = last.get(last.size() - 1).pose().getRotation();
      start =
          new Pose2d(
              inFrame(frame, startX, startY).getTranslation(),
              finalHeading.plus(Rotation2d.fromDegrees(options.startHeadingDegrees())));
      double dt = options.loopMs() / 1000.0;
      sim =
          new PreviewSim(
              profile,
              clearance,
              dt,
              start,
              disturbances,
              new ArrayList<>(),
              sourceText,
              recording,
              checkCancelled,
              moduleStart);
      var toTarget = frame.getTranslation().minus(start.getTranslation());
      if (toTarget.getNorm() > 1e-6 && options.speedMetersPerSec() > 0) {
        var velocity =
            new Translation2d(options.speedMetersPerSec(), 0)
                .rotateBy(
                    toTarget.getAngle().plus(Rotation2d.fromDegrees(options.speedAngleDegrees())));
        sim.startMoving(new ChassisSpeeds(velocity.getX(), velocity.getY(), 0));
      }
      follower = new Follower(profile.config(), dt);
      for (int i = 0; i < segments.size(); i++) {
        authored.put(segments.get(i), placement.segments().get(i));
      }
    }

    /** Which segment is being driven, or -1. */
    private int activeIndex() {
      return active.map(segments::indexOf).orElse(-1);
    }

    /** SegmentPreparer.request then readyFrom, with planning that takes whole loops. */
    private void drive(AutoSegment segment) {
      if (isActive(segment)) {
        return;
      }
      sim.requestSegment(segment);
      var pose = sim.pose;
      var existing = prepared.get(segment);
      boolean stale =
          existing != null
              && sim.simTime + 1e-9 >= existing.readyAt()
              && existing.plan().isPresent()
              && !existing.plan().orElseThrow().acceptsStart(pose);
      if (existing == null || stale) {
        if (stale) {
          droppedPlans++;
          sim.diagnostics.add(
              new DiagnosticEntry(
                  "WARNING",
                  "PLAN_DROPPED",
                  "Plan dropped: robot was %.2f m from where the plan starts"
                      .formatted(
                          existing.start().getTranslation().getDistance(pose.getTranslation())),
                  segment.id(),
                  null,
                  PreviewSchema.round6(sim.simTime),
                  declarationLine));
        }
        existing = prepare(segment, pose);
      }
      if (sim.simTime + 1e-9 < existing.readyAt()) {
        return;
      }
      var plan = existing.plan().filter(p -> p.acceptsStart(pose));
      if (plan.isEmpty()) {
        return;
      }
      sim.endSegment();
      follower.activateFromMeasured(plan.orElseThrow());
      active = Optional.of(segment);
      if (Double.isNaN(firstActivate)) {
        firstActivate = sim.simTime;
      }
      var source =
          new PreviewSim.SegmentSource(
              capturedLines.getOrDefault(authored.get(segment), ImmutableList.of()),
              declarationLine);
      sim.beginSegment(
          segment,
          segments.indexOf(segment),
          source,
          plan.orElseThrow(),
          plan.orElseThrow(),
          follower);
    }

    private boolean isActive(AutoSegment segment) {
      return active.equals(Optional.of(segment));
    }

    private void nextState() {
      state =
          switch (state) {
            case PLANNING -> activeIndex() >= 0 ? stateFor(activeIndex()) : state;
            case TO_STOP -> stateFor(activeIndex());
            case FINAL -> {
              if (follower.atGoal()) {
                aligned = sim.simTime;
                yield DONE;
              }
              yield state;
            }
            default -> state;
          };
    }

    /** Trailblazer.plan with the robot's speeds: plans from where the robot will be when ready. */
    private Preparation prepare(AutoSegment segment, Pose2d measured) {
      preparations++;
      var pose = Trailblazer.predict(measured, sim.speeds, planLoops * sim.dt);
      long startNs = System.nanoTime();
      Optional<PlannedPath> plan;
      try {
        plan = Optional.of(follower.plan(segment, pose));
      } catch (RuntimeException ex) {
        plan = Optional.empty();
        failedAt = sim.simTime;
        sim.diagnostics.add(
            new DiagnosticEntry(
                "ERROR",
                "PLAN_FAILED",
                "Could not plan " + segment.id() + ": " + ex.getMessage(),
                segment.id(),
                null,
                PreviewSchema.round6(sim.simTime),
                declarationLine));
      }
      computeMs += (System.nanoTime() - startNs) / 1_000_000.0;
      // Latency is the configured extra planning time, rounded up to whole loops: the result is
      // only checked once per loop. Measured compute time is reported, not simulated, so the
      // preview stays the same from run to run.
      double latencyMs =
          options.extraComputeMs() + (firstPreparation && options.coldJvm() ? COLD_JVM_MS : 0.0);
      firstPreparation = false;
      double loops = Math.max(1.0, Math.ceil(latencyMs / options.loopMs()));
      // Trailblazer times each plan when it first sees it done, and leads the next one by that
      planLoops = (int) Math.min(10.0, loops);
      var preparation = new Preparation(pose, sim.simTime + loops * sim.dt - 1e-9, plan);
      prepared.put(segment, preparation);
      return preparation;
    }

    private boolean released() {
      return sim.simTime + 1e-9 >= options.releaseMs() / 1000.0;
    }

    private String stateFor(int index) {
      return index == segments.size() - 1 ? FINAL : TO_STOP;
    }

    private void whileInState() {
      switch (state) {
        case PLANNING -> drive(segments.get(0));
        case TO_STOP -> {
          if (follower.atGoal() && Double.isNaN(waitArrival)) {
            waitArrival = sim.simTime;
          }
          if (released() && follower.atGoal()) {
            drive(segments.get(activeIndex() + 1));
          }
        }
        default -> {}
      }
    }

    void simulate() {
      sim.applyStartOffsets();
      sim.setState(state);
      int loop = 0;
      while (sim.simTime <= maxSeconds) {
        nextState();
        sim.setState(state);
        whileInState();
        var tick = sim.tick(segments.get(0).id(), 0);
        if (track != null && loop++ % 2 == 0) {
          track.add(
              new PointEntry(
                  PreviewSchema.round6(sim.pose.getX()), PreviewSchema.round6(sim.pose.getY())));
        }
        if (!Double.isNaN(aligned) && sim.simTime >= aligned + SETTLE_AFTER_ALIGNED_SECONDS) {
          break;
        }
        if (!Double.isNaN(failedAt) && active.isEmpty() && sim.simTime >= failedAt + 1.0) {
          break;
        }
        ChassisSpeeds command =
            active.isPresent()
                ? tick.commandedFieldSpeeds()
                : "COAST".equals(options.hold()) ? sim.speeds : new ChassisSpeeds();
        sim.advance(command);
      }
      sim.endSegment();
      if (Double.isNaN(aligned) && Double.isNaN(failedAt)) {
        sim.diagnostics.add(
            new DiagnosticEntry(
                "WARNING",
                "SEQUENCE_TIMEOUT",
                "Did not finish within %.1fs".formatted(maxSeconds),
                segments.get(segments.size() - 1).id(),
                null,
                PreviewSchema.round6(sim.simTime),
                declarationLine));
      }
    }
  }

  /** A sequence of segments placed at one spot, named after where it is placed. */
  record Placement(String name, List<AutoSegment> segments) {}

  /**
   * The sequences a class declares, by field name, with their placements, and its static {@link
   * AutoSegment} fields, so a cursor inside a segment picks a sequence that drives it.
   */
  record Sequences(Map<String, List<Placement>> byField, Map<String, AutoSegment> segmentFields) {
    boolean isEmpty() {
      return byField.isEmpty();
    }
  }

  private static final String PLANNING = "PLANNING";

  /** Driving a segment that ends in a stop before the next one, or holding there. */
  private static final String TO_STOP = "TO_STOP";

  private static final String FINAL = "FINAL";
  private static final String DONE = "DONE";
  private static final double MAX_SECONDS = 12.0;
  private static final double SWEEP_MAX_SECONDS = 6.0;
  private static final double SWEEP_STEP_METERS = 0.3;

  private static final double SETTLE_AFTER_ALIGNED_SECONDS = 0.3;

  private static final double COLD_JVM_MS = 38.0;

  /**
   * The approach frame: origin at the final pose, +x pointing from the sequence's first point to
   * its final pose.
   */
  private static Pose2d approachFrame(List<AutoSegment> segments) {
    var first = segments.get(0).goals().get(0).pose();
    var lastGoals = segments.get(segments.size() - 1).goals();
    var end = lastGoals.get(lastGoals.size() - 1).pose();
    if (segments.size() == 1 && lastGoals.size() < 2) {
      return end;
    }
    var delta = end.getTranslation().minus(first.getTranslation());
    return delta.getNorm() < 1e-6 ? end : new Pose2d(end.getTranslation(), delta.getAngle());
  }

  /** Where a placement's sequence ends, on {@code alliance}'s side. */
  private static Pose2d endPose(Placement placement, Alliance alliance, FieldGeometry field) {
    var last = placement.segments().get(placement.segments().size() - 1);
    return last.forAlliance(alliance, field).endPose();
  }

  private static Pose2d inFrame(Pose2d frame, double x, double y) {
    return new Pose2d(
        frame.getTranslation().plus(new Translation2d(x, y).rotateBy(frame.getRotation())),
        frame.getRotation());
  }

  /** The placements a static field holds: one sequence, or a map of them by name. */
  private static Optional<List<Placement>> placements(String fieldName, @Nullable Object value) {
    var single = sequence(value);
    if (single.isPresent()) {
      return Optional.of(ImmutableList.of(new Placement(fieldName, single.orElseThrow())));
    }
    if (value instanceof Map<?, ?> map && !map.isEmpty()) {
      List<Placement> placed = new ArrayList<>();
      for (var entry : map.entrySet()) {
        var segments = sequence(entry.getValue());
        if (segments.isEmpty()) {
          return Optional.empty();
        }
        placed.add(new Placement(String.valueOf(entry.getKey()), segments.orElseThrow()));
      }
      return Optional.of(placed);
    }
    return Optional.empty();
  }

  private static @Nullable Double round(double seconds) {
    return Double.isNaN(seconds) ? null : PreviewSchema.round6(seconds);
  }

  /** A nonempty {@code List<AutoSegment>}, or empty. */
  private static Optional<List<AutoSegment>> sequence(@Nullable Object value) {
    if (value instanceof List<?> list
        && !list.isEmpty()
        && list.stream().allMatch(AutoSegment.class::isInstance)) {
      return Optional.of(list.stream().map(AutoSegment.class::cast).toList());
    }
    return Optional.empty();
  }

  /** The sequence under the cursor: its declaration, or the first that drives the segment there. */
  private static @Nullable String sequenceAtCursor(
      PreviewRequest request, Sequences sequences, List<SegmentDescriptor> descriptors) {
    var named =
        SourceSpanAnalyzer.resolveSegmentAtCursor(
            descriptors, request.cursorLine(), request.previousSegmentId());
    if (named.isPresent()) {
      return named.orElseThrow();
    }
    var segmentField =
        SourceSpanAnalyzer.resolveSegmentAtCursor(
            SourceSpanAnalyzer.analyze(
                request.sourceText(),
                sequences.segmentFields().keySet().stream()
                    .map(name -> Map.entry(name, name))
                    .toList()),
            request.cursorLine(),
            null);
    if (segmentField.isEmpty()) {
      return null;
    }
    var segment = sequences.segmentFields().get(segmentField.orElseThrow());
    return sequences.byField().entrySet().stream()
        .filter(entry -> entry.getValue().get(0).segments().contains(segment))
        .findFirst()
        .map(Map.Entry::getKey)
        .orElse(null);
  }

  /** Time to align from a grid of start positions around the target, without disturbances. */
  private static List<SweepCell> sweep(
      Placement placement,
      Alliance alliance,
      FieldGeometry field,
      RobotProfile profile,
      FieldClearance clearance,
      AlignOptions options,
      Runnable checkCancelled,
      ModuleStart moduleStart) {
    Pose2d frame =
        approachFrame(
            placement.segments().stream()
                .map(segment -> segment.forAlliance(alliance, field))
                .toList());
    List<SweepCell> cells = new ArrayList<>();
    for (double x = -5.1; x <= 1.2 + 1e-9; x += SWEEP_STEP_METERS) {
      for (double y = -3.9; y <= 3.9 + 1e-9; y += SWEEP_STEP_METERS) {
        if (Math.hypot(x, y) < 0.25) {
          continue;
        }
        double aligned = Double.NaN;
        if (clearance.clearance(inFrame(frame, x, y)) > 0) {
          var flow =
              new Flow(
                  placement,
                  alliance,
                  field,
                  profile,
                  clearance,
                  options,
                  x,
                  y,
                  ImmutableList.of(),
                  "",
                  false,
                  ImmutableMap.of(),
                  null,
                  checkCancelled,
                  moduleStart);
          flow.maxSeconds = SWEEP_MAX_SECONDS;
          flow.simulate();
          aligned = flow.aligned;
        }
        cells.add(new SweepCell(PreviewSchema.round6(x), PreviewSchema.round6(y), round(aligned)));
      }
    }
    return cells;
  }

  /** Finds the static sequences and segments {@code cls} declares. */
  static Sequences extractSequences(Class<?> cls) {
    Map<String, List<Placement>> byField = new LinkedHashMap<>();
    Map<String, AutoSegment> segmentFields = new LinkedHashMap<>();
    try {
      for (Field field : cls.getDeclaredFields()) {
        if (!Modifier.isStatic(field.getModifiers()) || field.isEnumConstant()) {
          continue;
        }
        field.setAccessible(true);
        Object value = field.get(null);
        if (value instanceof AutoSegment segment) {
          segmentFields.put(field.getName(), segment);
        } else {
          placements(field.getName(), value)
              .ifPresent(found -> byField.put(field.getName(), found));
        }
      }
    } catch (ReflectiveOperationException | LinkageError ignored) {
      // Not a class we can read; preview it as an auto instead.
    }
    return new Sequences(byField, segmentFields);
  }

  static PreviewResult run(
      Class<?> cls,
      PreviewRequest request,
      Runnable checkCancelled,
      Sequences sequences,
      Map<AutoSegment, List<Integer>> capturedLines,
      long startNs) {
    Alliance alliance = "Red".equalsIgnoreCase(request.alliance()) ? Alliance.Red : Alliance.Blue;
    RobotProfile profile = PreviewRunner.robotProfile(request);
    PreviewField field = PreviewRunner.fieldFor(cls);
    FieldClearance clearance = PreviewRunner.buildClearance(profile, alliance, field);
    AlignOptions options = request.align();
    var byField = sequences.byField();

    var names = new ArrayList<>(byField.keySet());
    List<SegmentDescriptor> descriptors =
        SourceSpanAnalyzer.analyze(
                request.sourceText(), names.stream().map(name -> Map.entry(name, name)).toList())
            .stream()
            .map(descriptor ->
                descriptor.withLimits(
                    byField.get(descriptor.id()).get(0).segments().get(0).limits().describe()))
            .toList();
    String sequenceName = request.segmentId();
    if ((sequenceName == null || !byField.containsKey(sequenceName)) && request.cursorLine() > 0) {
      sequenceName = sequenceAtCursor(request, sequences, descriptors);
    }
    if (sequenceName == null || !byField.containsKey(sequenceName)) {
      sequenceName =
          request.previousSegmentId() != null && byField.containsKey(request.previousSegmentId())
              ? request.previousSegmentId()
              : names.get(0);
    }
    String selected = sequenceName;
    List<Placement> placements = byField.get(selected);
    Placement placement =
        placements.stream()
            .filter(p -> p.name().equals(options.instance()))
            .findFirst()
            .orElseGet(() -> placements.get(0));
    Integer declarationLine =
        descriptors.stream()
            .filter(d -> d.fieldName().equals(selected))
            .map(SegmentDescriptor::declarationStartLine)
            .filter(line -> line > 0)
            .findFirst()
            .orElse(null);

    var flow =
        new Flow(
            placement,
            alliance,
            field.geometry(),
            profile,
            clearance,
            options,
            options.startXMeters(),
            options.startYMeters(),
            request.disturbances(),
            request.sourceText(),
            true,
            capturedLines,
            declarationLine,
            checkCancelled,
            request.startModules());
    flow.simulate();

    List<AlignRun> others = new ArrayList<>();
    if (options.others()) {
      for (Placement other : placements) {
        if (Objects.equals(other, placement)) {
          continue;
        }
        var run =
            new Flow(
                other,
                alliance,
                field.geometry(),
                profile,
                clearance,
                options,
                options.startXMeters(),
                options.startYMeters(),
                ImmutableList.of(),
                "",
                false,
                ImmutableMap.of(),
                null,
                checkCancelled,
                request.startModules());
        run.track = new ArrayList<>();
        run.simulate();
        others.add(new AlignRun(other.name(), run.track, round(run.aligned)));
      }
    }

    List<SweepCell> sweep =
        options.sweep()
            ? sweep(
                placement,
                alliance,
                field.geometry(),
                profile,
                clearance,
                options,
                checkCancelled,
                request.startModules())
            : ImmutableList.of();
    var summary =
        new AlignSummary(
            selected,
            placement.name(),
            placements.stream()
                .map(p ->
                    new AlignInstance(
                        p.name(),
                        PreviewRunner.toPoseEntry(endPose(p, alliance, field.geometry()))))
                .toList(),
            placement.segments().size() > 1,
            PreviewRunner.toPoseEntry(endPose(placement, alliance, field.geometry())),
            PreviewRunner.toPoseEntry(flow.frame),
            PreviewRunner.toPoseEntry(flow.start),
            PreviewSchema.round6(options.releaseMs() / 1000.0),
            flow.preparations,
            flow.droppedPlans,
            PreviewSchema.round6(flow.preparations > 0 ? flow.computeMs / flow.preparations : 0.0),
            round(flow.firstActivate),
            round(flow.waitArrival),
            round(flow.aligned),
            sweep,
            others);
    return PreviewRunner.buildResult(
        cls,
        request,
        profile,
        alliance == Alliance.Red ? "Red" : "Blue",
        "SEGMENT",
        selected,
        descriptors,
        flow.start,
        flow.sim,
        startNs,
        field.name(),
        summary);
  }

  private LiveStartPreview() {}
}
