package com.team581.trailblazer3.preview;

import com.google.common.collect.ImmutableList;
import com.google.common.collect.ImmutableMap;
import com.team581.trailblazer3.model.AlignPath;
import com.team581.trailblazer3.model.AutoSegment;
import com.team581.trailblazer3.model.FieldClearance;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewRunner.RobotProfile;
import com.team581.trailblazer3.preview.PreviewSchema.AlignOptions;
import com.team581.trailblazer3.preview.PreviewSchema.AlignSummary;
import com.team581.trailblazer3.preview.PreviewSchema.DiagnosticEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.SegmentDescriptor;
import com.team581.trailblazer3.preview.PreviewSchema.SweepCell;
import com.team581.trailblazer3.runtime.Trailblazer;
import com.team581.trailblazer3.runtime.Trailblazer.PreparedSegment;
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
    private record Preparation(Pose2d start, double readyAt, Optional<PreparedSegment> plan) {}

    final PreviewSim sim;
    final Pose2d start;
    int preparations;
    int droppedPlans;
    double computeMs;
    double firstActivate = Double.NaN;
    double waitArrival = Double.NaN;
    double aligned = Double.NaN;
    double maxSeconds = MAX_SECONDS;

    private final AutoSegment direct;
    private final AutoSegment toWait;
    private final AutoSegment fromWait;
    private final FieldClearance clearance;
    private final AlignOptions options;
    private final Map<AutoSegment, List<Integer>> capturedLines;
    private final Map<AutoSegment, AutoSegment> authored = new HashMap<>();
    private final @Nullable Integer declarationLine;
    private final Trailblazer follower;
    private final Map<AutoSegment, Preparation> prepared = new HashMap<>();
    private Optional<AutoSegment> active = Optional.empty();
    private String state = "PLANNING";
    private boolean firstPreparation = true;
    private double failedAt = Double.NaN;

    Flow(
        AlignPath path,
        Alliance alliance,
        RobotProfile profile,
        FieldClearance clearance,
        AlignOptions options,
        double startX,
        double startY,
        Pose2d frame,
        List<PreviewSchema.DisturbanceEvent> disturbances,
        List<DiagnosticEntry> diagnostics,
        String sourceText,
        boolean recording,
        Map<AutoSegment, List<Integer>> capturedLines,
        @Nullable Integer declarationLine,
        Runnable checkCancelled) {
      direct = field(path.direct(), alliance);
      toWait = path.waits() ? field(path.toWait(), alliance) : direct;
      fromWait = path.waits() ? field(path.fromWait(), alliance) : direct;
      this.clearance = clearance;
      this.options = options;
      this.capturedLines = capturedLines;
      this.declarationLine = declarationLine;
      var position = inFrame(frame, startX, startY);
      var finalHeading = direct.goals().get(direct.goals().size() - 1).pose().getRotation();
      start =
          new Pose2d(
              position.getTranslation(),
              finalHeading.plus(Rotation2d.fromDegrees(options.startHeadingDegrees())));
      double dt = options.loopMs() / 1000.0;
      sim =
          new PreviewSim(
              profile,
              clearance,
              dt,
              start,
              disturbances,
              diagnostics,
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
      follower =
          new Trailblazer(
              () -> sim.simTime, profile.spec(), profile.calibration(), dt, Optional.of(clearance));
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
                  "Plan dropped: robot moved %.2f m while planning"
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

    private AutoSegment field(AutoSegment blue, Alliance alliance) {
      return blue.forAlliance(alliance, PreviewRunner.FIELD_2026);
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

    private Preparation prepare(AutoSegment segment, Pose2d pose) {
      preparations++;
      long startNs = System.nanoTime();
      Optional<PreparedSegment> plan;
      try {
        plan = Optional.of(follower.prepare(segment, clearance, pose));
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
      while (sim.simTime <= maxSeconds) {
        nextState();
        sim.setState(state);
        whileInState();
        var tick = sim.tick(mechanismReady() ? direct.id() : toWait.id(), 0);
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
  private static Pose2d approachFrame(AlignPath path, Alliance alliance) {
    var goals = path.direct().forAlliance(alliance, PreviewRunner.FIELD_2026).goals();
    var end = goals.get(goals.size() - 1).pose();
    if (goals.size() < 2) {
      return end;
    }
    var delta = end.getTranslation().minus(goals.get(0).pose().getTranslation());
    return delta.getNorm() < 1e-6 ? end : new Pose2d(end.getTranslation(), delta.getAngle());
  }

  private static Pose2d inFrame(Pose2d frame, double x, double y) {
    return new Pose2d(
        frame.getTranslation().plus(new Translation2d(x, y).rotateBy(frame.getRotation())),
        frame.getRotation());
  }

  private static @Nullable Double round(double seconds) {
    return Double.isNaN(seconds) ? null : PreviewSchema.round6(seconds);
  }

  /** Time to align from a grid of start positions around the target, without disturbances. */
  private static List<SweepCell> sweep(
      AlignPath path,
      Alliance alliance,
      RobotProfile profile,
      FieldClearance clearance,
      AlignOptions options,
      Pose2d frame,
      Runnable checkCancelled) {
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
                  profile,
                  clearance,
                  options,
                  x,
                  y,
                  frame,
                  ImmutableList.of(),
                  new ArrayList<>(),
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

  /** Finds the align paths a class declares: static {@link AlignPath} fields or enum constants. */
  static Map<String, AlignPath> extractTargets(Class<?> cls) {
    Map<String, AlignPath> targets = new LinkedHashMap<>();
    try {
      for (Field field : cls.getDeclaredFields()) {
        if (Modifier.isStatic(field.getModifiers()) && field.getType() == AlignPath.class) {
          field.setAccessible(true);
          if (field.get(null) instanceof AlignPath path) {
            targets.put(field.getName(), path);
          }
        }
      }
      Object[] constants = cls.getEnumConstants();
      if (constants != null) {
        for (Object constant : constants) {
          for (Field field : cls.getDeclaredFields()) {
            if (!Modifier.isStatic(field.getModifiers()) && field.getType() == AlignPath.class) {
              field.setAccessible(true);
              if (field.get(constant) instanceof AlignPath path) {
                targets.put(((Enum<?>) constant).name(), path);
              }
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
      Map<String, AlignPath> targets,
      Map<AutoSegment, List<Integer>> capturedLines,
      long startNs) {
    Alliance alliance = "Red".equalsIgnoreCase(request.alliance()) ? Alliance.Red : Alliance.Blue;
    RobotProfile profile = PreviewRunner.robotProfile(request.robotConfigId());
    FieldClearance clearance = PreviewRunner.buildClearance(profile, alliance);
    AlignOptions options = request.align();

    var names = new ArrayList<>(targets.keySet());
    List<SegmentDescriptor> descriptors =
        SourceSpanAnalyzer.analyze(
            request.sourceText(), names.stream().map(name -> Map.entry(name, name)).toList());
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
    AlignPath path = targets.get(selected);
    Integer declarationLine =
        descriptors.stream()
            .filter(d -> d.fieldName().equals(selected))
            .map(SegmentDescriptor::declarationStartLine)
            .filter(line -> line > 0)
            .findFirst()
            .orElse(null);

    Pose2d frame = approachFrame(path, alliance);
    var flow =
        new Flow(
            path,
            alliance,
            profile,
            clearance,
            options,
            options.startXMeters(),
            options.startYMeters(),
            frame,
            request.disturbances(),
            new ArrayList<>(),
            request.sourceText(),
            true,
            capturedLines,
            declarationLine,
            checkCancelled);
    flow.simulate();

    List<SweepCell> sweep =
        options.sweep()
            ? sweep(path, alliance, profile, clearance, options, frame, checkCancelled)
            : ImmutableList.of();
    var summary =
        new AlignSummary(
            targetName,
            path.waits(),
            PreviewRunner.toPoseEntry(frame),
            PreviewRunner.toPoseEntry(flow.start),
            PreviewSchema.round6(options.mechanismReadyMs() / 1000.0),
            flow.preparations,
            flow.droppedPlans,
            PreviewSchema.round6(flow.preparations > 0 ? flow.computeMs / flow.preparations : 0.0),
            round(flow.firstActivate),
            round(flow.waitArrival),
            round(flow.aligned),
            sweep);
    return PreviewRunner.buildResult(
        cls,
        request,
        profile,
        alliance == Alliance.Red ? "Red" : "Blue",
        "SEGMENT",
        targetName,
        descriptors,
        flow.start,
        flow.sim,
        startNs,
        summary);
  }

  private AlignPreview() {}
}
