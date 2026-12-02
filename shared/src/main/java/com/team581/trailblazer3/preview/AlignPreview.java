package com.team581.trailblazer3.preview;

import com.google.common.collect.ImmutableList;
import com.google.common.collect.ImmutableMap;
import com.team581.trailblazer3.AlignPath;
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
 * Previews teleop auto align: one button press on an {@link AlignPath}, following the same steps as
 * the robot's AutoAlign (plan while holding, drive to the wait point, wait for the mechanism, drive
 * to the final pose) with the real Trailblazer planner and follower.
 */
final class AlignPreview {
  /** One press of align, step for step with the robot's AutoAlign state machine. */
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

    private final AutoSegment direct;
    private final AutoSegment toWait;
    private final AutoSegment fromWait;
    private final FieldClearance clearance;
    private final AlignOptions options;
    private final Map<AutoSegment, List<Integer>> capturedLines;
    private final Map<AutoSegment, AutoSegment> authored = new HashMap<>();
    private final @Nullable Integer declarationLine;
    private final Follower follower;
    private final Map<AutoSegment, Preparation> prepared = new HashMap<>();
    private Optional<AutoSegment> active = Optional.empty();

    /** Trailblazer's lead: how many loops the last plan took, so a moving press plans from ahead */
    private int planLoops = 1;

    private String state = "PLANNING";
    private boolean firstPreparation = true;
    private double failedAt = Double.NaN;

    Flow(
        AlignPath path,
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
        Runnable checkCancelled) {
      direct = path.direct().forAlliance(alliance, field);
      toWait = path.waits() ? path.toWait().forAlliance(alliance, field) : direct;
      fromWait = path.waits() ? path.fromWait().forAlliance(alliance, field) : direct;
      this.clearance = clearance;
      this.options = options;
      this.capturedLines = capturedLines;
      this.declarationLine = declarationLine;
      frame = approachFrame(path, alliance, field);
      var finalHeading = direct.goals().get(direct.goals().size() - 1).pose().getRotation();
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
              checkCancelled);
      var toTarget = frame.getTranslation().minus(start.getTranslation());
      if (toTarget.getNorm() > 1e-6 && options.speedMetersPerSec() > 0) {
        var velocity =
            new Translation2d(options.speedMetersPerSec(), 0)
                .rotateBy(
                    toTarget.getAngle().plus(Rotation2d.fromDegrees(options.speedAngleDegrees())));
        sim.speeds = new ChassisSpeeds(velocity.getX(), velocity.getY(), 0);
      }
      follower = new Follower(profile.config(), dt);
      authored.put(direct, path.direct());
      authored.put(toWait, path.toWait());
      authored.put(fromWait, path.fromWait());
    }

    /** SegmentPreparer.request then readyFrom, with planning that takes whole loops. */
    private void drive(AutoSegment segment) {
      if (isActive(segment)) {
        return;
      }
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
      int index = segment.equals(fromWait) && !segment.equals(direct) ? 1 : 0;
      sim.beginSegment(segment, index, source, pose, follower);
    }

    private boolean isActive(AutoSegment segment) {
      return active.equals(Optional.of(segment));
    }

    private boolean mechanismReady() {
      return sim.simTime + 1e-9 >= options.mechanismReadyMs() / 1000.0;
    }

    private void nextState() {
      state =
          switch (state) {
            case "PLANNING" -> {
              if (isActive(direct)) {
                yield "ALIGNING";
              }
              yield isActive(toWait) ? "WAITING" : state;
            }
            case "WAITING" -> isActive(fromWait) ? "ALIGNING" : state;
            case "ALIGNING" -> {
              if (follower.atGoal()) {
                aligned = sim.simTime;
                yield "ALIGNED";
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
        plan = Optional.of(follower.plan(segment, clearance, pose));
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

    private void whileInState() {
      switch (state) {
        case "PLANNING" -> drive(mechanismReady() ? direct : toWait);
        case "WAITING" -> {
          if (follower.atGoal() && Double.isNaN(waitArrival)) {
            waitArrival = sim.simTime;
          }
          if (mechanismReady() && follower.atGoal()) {
            drive(fromWait);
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
        var tick = sim.tick(mechanismReady() ? direct.id() : toWait.id(), 0);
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
                "ALIGN_TIMEOUT",
                "Did not align within %.1fs".formatted(maxSeconds),
                direct.id(),
                null,
                PreviewSchema.round6(sim.simTime),
                declarationLine));
      }
    }
  }

  private static final double MAX_SECONDS = 12.0;
  private static final double SWEEP_MAX_SECONDS = 6.0;
  private static final double SWEEP_STEP_METERS = 0.3;
  private static final double SETTLE_AFTER_ALIGNED_SECONDS = 0.3;

  private static final double COLD_JVM_MS = 38.0;

  /** The approach frame: origin at the final pose, +x pointing along the path's last approach. */
  private static Pose2d approachFrame(AlignPath path, Alliance alliance, FieldGeometry field) {
    var goals = path.direct().forAlliance(alliance, field).goals();
    var end = goals.get(goals.size() - 1).pose();
    if (goals.size() < 2) {
      return end;
    }
    var delta = end.getTranslation().minus(goals.get(0).pose().getTranslation());
    return delta.getNorm() < 1e-6 ? end : new Pose2d(end.getTranslation(), delta.getAngle());
  }

  private static Pose2d forAlliance(Pose2d blue, Alliance alliance, FieldGeometry field) {
    return alliance == Alliance.Blue ? blue : field.flipPose(blue);
  }

  private static Pose2d inFrame(Pose2d frame, double x, double y) {
    return new Pose2d(
        frame.getTranslation().plus(new Translation2d(x, y).rotateBy(frame.getRotation())),
        frame.getRotation());
  }

  private static Optional<List<AlignPath>> paths(@Nullable Object value) {
    if (value instanceof AlignPath path) {
      return Optional.of(ImmutableList.of(path));
    }
    if (value instanceof List<?> list
        && !list.isEmpty()
        && list.stream().allMatch(AlignPath.class::isInstance)) {
      return Optional.of(list.stream().map(AlignPath.class::cast).toList());
    }
    return Optional.empty();
  }

  private static @Nullable Double round(double seconds) {
    return Double.isNaN(seconds) ? null : PreviewSchema.round6(seconds);
  }

  /** Time to align from a grid of start positions around the target, without disturbances. */
  private static List<SweepCell> sweep(
      AlignPath path,
      Alliance alliance,
      FieldGeometry field,
      RobotProfile profile,
      FieldClearance clearance,
      AlignOptions options,
      Runnable checkCancelled) {
    Pose2d frame = approachFrame(path, alliance, field);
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
                  path,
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
                  checkCancelled);
          flow.maxSeconds = SWEEP_MAX_SECONDS;
          flow.simulate();
          aligned = flow.aligned;
        }
        cells.add(new SweepCell(PreviewSchema.round6(x), PreviewSchema.round6(y), round(aligned)));
      }
    }
    return cells;
  }

  /**
   * Finds the align targets a class declares, each with its placements: static {@link AlignPath}
   * fields or lists, or enum constants holding one.
   */
  static Map<String, List<AlignPath>> extractTargets(Class<?> cls) {
    Map<String, List<AlignPath>> targets = new LinkedHashMap<>();
    try {
      for (Field field : cls.getDeclaredFields()) {
        if (Modifier.isStatic(field.getModifiers()) && !field.isEnumConstant()) {
          field.setAccessible(true);
          paths(field.get(null)).ifPresent(paths -> targets.put(field.getName(), paths));
        }
      }
      Object[] constants = cls.getEnumConstants();
      if (constants != null) {
        for (Object constant : constants) {
          for (Field field : cls.getDeclaredFields()) {
            if (!Modifier.isStatic(field.getModifiers())) {
              field.setAccessible(true);
              paths(field.get(constant))
                  .ifPresent(paths -> targets.put(((Enum<?>) constant).name(), paths));
            }
          }
        }
      }
    } catch (ReflectiveOperationException | LinkageError ignored) {
      // Not an align class we can read; preview it as an auto instead.
    }
    return targets;
  }

  static PreviewResult run(
      Class<?> cls,
      PreviewRequest request,
      Runnable checkCancelled,
      Map<String, List<AlignPath>> targets,
      Map<AutoSegment, List<Integer>> capturedLines,
      long startNs) {
    Alliance alliance = "Red".equalsIgnoreCase(request.alliance()) ? Alliance.Red : Alliance.Blue;
    RobotProfile profile = PreviewRunner.robotProfile(request.robotConfigId());
    PreviewField field = PreviewRunner.fieldFor(cls);
    FieldClearance clearance = PreviewRunner.buildClearance(profile, alliance, field);
    AlignOptions options = request.align();

    var names = new ArrayList<>(targets.keySet());
    List<SegmentDescriptor> descriptors =
        SourceSpanAnalyzer.analyze(
                request.sourceText(), names.stream().map(name -> Map.entry(name, name)).toList())
            .stream()
            .map(descriptor ->
                descriptor.withLimits(
                    targets.get(descriptor.id()).get(0).direct().limits().describe()))
            .toList();
    String targetName = request.segmentId();
    if ((targetName == null || !targets.containsKey(targetName)) && request.cursorLine() > 0) {
      targetName =
          SourceSpanAnalyzer.resolveSegmentAtCursor(
                  descriptors, request.cursorLine(), request.previousSegmentId())
              .orElse(null);
    }
    if (targetName == null || !targets.containsKey(targetName)) {
      targetName =
          request.previousSegmentId() != null && targets.containsKey(request.previousSegmentId())
              ? request.previousSegmentId()
              : names.get(0);
    }
    String selected = targetName;
    List<AlignPath> placements = targets.get(selected);
    AlignPath path =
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
            path,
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
            checkCancelled);
    flow.simulate();

    List<AlignRun> others = new ArrayList<>();
    if (options.others()) {
      for (AlignPath other : placements) {
        if (Objects.equals(other, path)) {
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
                checkCancelled);
        run.track = new ArrayList<>();
        run.simulate();
        others.add(new AlignRun(other.name(), run.track, round(run.aligned)));
      }
    }

    List<SweepCell> sweep =
        options.sweep()
            ? sweep(path, alliance, field.geometry(), profile, clearance, options, checkCancelled)
            : ImmutableList.of();
    var summary =
        new AlignSummary(
            selected,
            path.name(),
            placements.stream()
                .map(p ->
                    new AlignInstance(
                        p.name(),
                        PreviewRunner.toPoseEntry(
                            forAlliance(p.target(), alliance, field.geometry()))))
                .toList(),
            path.waits(),
            PreviewRunner.toPoseEntry(forAlliance(path.target(), alliance, field.geometry())),
            PreviewRunner.toPoseEntry(flow.frame),
            PreviewRunner.toPoseEntry(flow.start),
            PreviewSchema.round6(options.mechanismReadyMs() / 1000.0),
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

  private AlignPreview() {}
}
