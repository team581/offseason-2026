package com.team581.trailblazer3.preview;

import static java.util.Objects.requireNonNull;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.config.Field2026;
import com.team581.trailblazer3.config.TrailblazerConfig;
import com.team581.trailblazer3.math.PathBuilder;
import com.team581.trailblazer3.model.AutoSegment;
import com.team581.trailblazer3.model.EmpiricalDriveCalibration;
import com.team581.trailblazer3.model.FieldClearance;
import com.team581.trailblazer3.model.FieldGeometry;
import com.team581.trailblazer3.model.Goal;
import com.team581.trailblazer3.model.HeadingPlan;
import com.team581.trailblazer3.model.RobotDrivetrainSpec;
import com.team581.trailblazer3.model.TickResult;
import com.team581.trailblazer3.model.TickResult.LimitingFactor;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.DiagnosticEntry;
import com.team581.trailblazer3.preview.PreviewSchema.DisturbanceEvent;
import com.team581.trailblazer3.preview.PreviewSchema.KeepoutPolygon;
import com.team581.trailblazer3.preview.PreviewSchema.KeepoutSet;
import com.team581.trailblazer3.preview.PreviewSchema.MathPathEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PhaseTimings;
import com.team581.trailblazer3.preview.PreviewSchema.PointEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PoseEntry;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.RobotFootprint;
import com.team581.trailblazer3.preview.PreviewSchema.SegmentDescriptor;
import com.team581.trailblazer3.preview.PreviewSchema.WaypointEntry;
import com.team581.trailblazer3.preview.SourceSpanAnalyzer.WaypointSpan;
import com.team581.trailblazer3.runtime.Trailblazer;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.lang.reflect.Constructor;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Objects;
import java.util.Optional;
import java.util.Set;
import org.jspecify.annotations.Nullable;

/**
 * Shared desktop preview runner executing the exact robot {@link PathBuilder} and closed-loop
 * {@link Trailblazer} follower in single-segment or whole-auto mode across {@code Blue}/{@code Red}
 * alliances and robot configurations ({@code 581}, {@code 9991}, {@code 9981}).
 */
@SuppressWarnings("EmptyCatch")
public final class PreviewRunner {
  /** Parameters for a single preview execution. */
  public record PreviewRequest(
      String autoClassName,
      String scope,
      @Nullable String segmentId,
      int cursorLine,
      @Nullable String previousSegmentId,
      String alliance,
      String robotConfigId,
      long seed,
      String sourceText,
      double compileMs,
      BuildIdentity buildIdentity,
      List<DisturbanceEvent> disturbances,
      PreviewSchema.AlignOptions align) {
    public PreviewRequest(
        String autoClassName,
        String scope,
        @Nullable String segmentId,
        int cursorLine,
        @Nullable String previousSegmentId,
        String alliance,
        String robotConfigId,
        long seed,
        String sourceText,
        double compileMs,
        BuildIdentity buildIdentity,
        List<DisturbanceEvent> disturbances) {
      this(
          autoClassName,
          scope,
          segmentId,
          cursorLine,
          previousSegmentId,
          alliance,
          robotConfigId,
          seed,
          sourceText,
          compileMs,
          buildIdentity,
          disturbances,
          PreviewSchema.AlignOptions.DEFAULT);
    }

    public PreviewRequest(
        String autoClassName,
        String scope,
        @Nullable String segmentId,
        int cursorLine,
        @Nullable String previousSegmentId,
        String alliance,
        String robotConfigId,
        long seed,
        String sourceText,
        double compileMs,
        BuildIdentity buildIdentity) {
      this(
          autoClassName,
          scope,
          segmentId,
          cursorLine,
          previousSegmentId,
          alliance,
          robotConfigId,
          seed,
          sourceText,
          compileMs,
          buildIdentity,
          ImmutableList.of());
    }

    public PreviewRequest {
      requireNonNull(autoClassName);
      requireNonNull(scope);
      requireNonNull(alliance);
      requireNonNull(robotConfigId);
      requireNonNull(sourceText);
      requireNonNull(buildIdentity);
      disturbances = disturbances == null ? ImmutableList.of() : List.copyOf(disturbances);
      align = align == null ? PreviewSchema.AlignOptions.DEFAULT : align;
    }
  }

  /**
   * Robot drivetrain, wheel c-c, 3-inch bumper, and 2026 max intake extension configuration for a
   * team number.
   */
  public record RobotProfile(
      String id,
      RobotDrivetrainSpec spec,
      EmpiricalDriveCalibration calibration,
      double wheelBaseMeters,
      double trackWidthMeters,
      double bumperHalfLengthMeters,
      double bumperHalfWidthMeters,
      double intakeExtensionMeters,
      double clearanceHalfSizeMeters) {}

  private record ExtractedAuto(
      Pose2d startPose, List<NamedSegment> segments, List<DiagnosticEntry> diagnostics) {}

  private record NamedSegment(String fieldName, AutoSegment segment, AutoSegment authoredSegment) {
    private NamedSegment(String fieldName, AutoSegment segment) {
      this(fieldName, segment, segment);
    }
  }

  public static final FieldGeometry FIELD_2026 = Field2026.FIELD_2026;

  static final double DT_SECONDS = 0.020;
  private static final double MAX_SEGMENT_SIM_SECONDS = 25.0;
  private static final List<String> KEEPOUT_NAMES =
      List.of(
          "blue-right-barrier",
          "blue-left-barrier",
          "blue-hub",
          "blue-climb-tower",
          "red-right-barrier",
          "red-left-barrier",
          "red-hub",
          "red-climb-tower");

  /** Builds the 2026 field clearance model for the given robot profile and alliance. */
  public static FieldClearance buildClearance(RobotProfile profile, Alliance alliance) {
    return Field2026.clearance(profile.clearanceHalfSizeMeters()).forAlliance(alliance);
  }

  /** Returns the {@link RobotProfile} for {@code 581}, {@code 9991}, or {@code 9981}. */
  public static RobotProfile robotProfile(String robotConfigId) {
    double bumperSideThickness = Units.inchesToMeters(3.0);
    double maxIntakeExt2026 = Units.inchesToMeters(11.8);
    double clearanceHalfSize = Units.inchesToMeters(35.0 / 2.0);
    return switch (robotConfigId == null ? "581" : robotConfigId.trim()) {
      case "9991" -> {
        double modX = Units.inchesToMeters(10.0);
        double modY = Units.inchesToMeters(12.0);
        var spec =
            new RobotDrivetrainSpec(
                59.0,
                4.95,
                Units.inchesToMeters(2.0),
                7.846153846153847,
                11.314285714285717,
                ImmutableList.of(
                    new Translation2d(modX, modY),
                    new Translation2d(modX, -modY),
                    new Translation2d(-modX, modY),
                    new Translation2d(-modX, -modY)),
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                120.0,
                0.20);
        yield new RobotProfile(
            "9991",
            spec,
            TrailblazerConfig.OFFSEASON,
            modX * 2.0,
            modY * 2.0,
            modX + bumperSideThickness,
            modY + bumperSideThickness,
            maxIntakeExt2026,
            clearanceHalfSize);
      }
      case "9981" -> {
        double modX = Units.inchesToMeters(11.0);
        double modY = Units.inchesToMeters(11.75);
        var spec =
            new RobotDrivetrainSpec(
                56.0,
                4.80,
                Units.inchesToMeters(2.0),
                7.673684210526316,
                12.1,
                ImmutableList.of(
                    new Translation2d(modX, modY),
                    new Translation2d(modX, -modY),
                    new Translation2d(-modX, modY),
                    new Translation2d(-modX, -modY)),
                DCMotor.getKrakenX60(1),
                DCMotor.getKrakenX44(1),
                90.0,
                0.20);
        yield new RobotProfile(
            "9981",
            spec,
            TrailblazerConfig.NEW_MEMBER,
            modX * 2.0,
            modY * 2.0,
            modX + bumperSideThickness,
            modY + bumperSideThickness,
            maxIntakeExt2026,
            clearanceHalfSize);
      }
      default -> {
        double modX = Units.inchesToMeters(11.0);
        double modY = Units.inchesToMeters(11.75);
        var spec =
            new RobotDrivetrainSpec(
                61.2,
                5.20,
                Units.inchesToMeters(2.0),
                7.673684210526316,
                12.1,
                ImmutableList.of(
                    new Translation2d(modX, modY),
                    new Translation2d(modX, -modY),
                    new Translation2d(-modX, modY),
                    new Translation2d(-modX, -modY)),
                DCMotor.getKrakenX60Foc(1),
                DCMotor.getKrakenX44Foc(1),
                120.0,
                0.20);
        yield new RobotProfile(
            "581",
            spec,
            TrailblazerConfig.COMP,
            modX * 2.0,
            modY * 2.0,
            modX + bumperSideThickness,
            modY + bumperSideThickness,
            maxIntakeExt2026,
            clearanceHalfSize);
      }
    };
  }

  /** Executes a preview request against a loaded auto class and returns a {@link PreviewResult}. */
  public static PreviewResult run(
      Class<?> autoClass, PreviewRequest request, Runnable checkCancelled) {
    requireNonNull(autoClass);
    requireNonNull(request);
    requireNonNull(checkCancelled);

    long startNs = System.nanoTime();
    checkCancelled.run();

    Alliance alliance = "Red".equalsIgnoreCase(request.alliance()) ? Alliance.Red : Alliance.Blue;
    String allianceName = alliance == Alliance.Red ? "Red" : "Blue";
    RobotProfile profile = robotProfile(request.robotConfigId());
    FieldClearance clearance = buildClearance(profile, alliance);

    var capturedLines = new IdentityHashMap<AutoSegment, List<Integer>>();
    var alignTargets =
        AutoSegment.Builder.captureGoalSources(
            autoClass.getName(), capturedLines::put, () -> AlignPreview.extractTargets(autoClass));
    if (!alignTargets.isEmpty()) {
      return AlignPreview.run(
          autoClass, request, checkCancelled, alignTargets, capturedLines, startNs);
    }
    ExtractedAuto extracted =
        AutoSegment.Builder.captureGoalSources(
            autoClass.getName(), capturedLines::put, () -> extractAuto(autoClass, profile));
    List<DiagnosticEntry> diagnostics = new ArrayList<>(extracted.diagnostics());

    List<Map.Entry<String, String>> knownPairs = new ArrayList<>();
    for (NamedSegment ns : extracted.segments()) {
      knownPairs.add(Map.entry(ns.fieldName(), ns.segment().id()));
    }
    List<SegmentDescriptor> segmentDescriptors =
        SourceSpanAnalyzer.analyze(request.sourceText(), knownPairs);

    Map<String, List<Integer>> waypointLinesByField = new LinkedHashMap<>();
    if (extracted.segments().stream()
        .anyMatch(segment -> !capturedLines.containsKey(segment.authoredSegment()))) {
      for (var rawSeg : SourceSpanAnalyzer.parseRawSegments(request.sourceText())) {
        waypointLinesByField.put(rawSeg.fieldName(), rawSeg.waypointLines());
      }
    }

    String requestedScope = request.scope().toUpperCase(Locale.ROOT);
    String targetSegmentId = request.segmentId();
    if (!"WHOLE_AUTO".equals(requestedScope)) {
      if ((targetSegmentId == null || targetSegmentId.isBlank()) && request.cursorLine() > 0) {
        targetSegmentId =
            SourceSpanAnalyzer.resolveSegmentAtCursor(
                    segmentDescriptors, request.cursorLine(), request.previousSegmentId())
                .orElse(null);
      }
    }

    int targetSegmentIndex = -1;
    if (!"WHOLE_AUTO".equals(requestedScope)
        && targetSegmentId != null
        && !targetSegmentId.isBlank()) {
      for (int i = 0; i < extracted.segments().size(); i++) {
        NamedSegment ns = extracted.segments().get(i);
        if (ns.segment().id().equals(targetSegmentId) || ns.fieldName().equals(targetSegmentId)) {
          targetSegmentIndex = i;
          break;
        }
      }
    }

    String effectiveScope = targetSegmentIndex >= 0 ? "SEGMENT" : "WHOLE_AUTO";
    String activeSegmentId =
        targetSegmentIndex >= 0
            ? extracted.segments().get(targetSegmentIndex).segment().id()
            : "WHOLE_AUTO";

    Pose2d allianceAutoStart =
        alliance == Alliance.Blue
            ? extracted.startPose()
            : FIELD_2026.flipPose(extracted.startPose());

    Pose2d entryPose = allianceAutoStart;
    int firstSegIdx = 0;
    int lastSegIdx = extracted.segments().size() - 1;
    if (targetSegmentIndex >= 0) {
      firstSegIdx = targetSegmentIndex;
      lastSegIdx = targetSegmentIndex;

      for (int i = 0; i < targetSegmentIndex; i++) {
        checkCancelled.run();
        var prior = extracted.segments().get(i).segment();
        AutoSegment priorSeg = prior.forAlliance(alliance, FIELD_2026);
        try {
          var priorPath =
              PathBuilder.build(
                  entryPose.getTranslation(),
                  priorSeg.goals(),
                  profile.calibration().maxBrakingDeceleration(),
                  clearance);
          Pose2d[] sampled =
              Trailblazer.sampleSegmentPoses(entryPose, priorPath, priorSeg.goals(), 0.10);
          entryPose =
              sampled.length > 0
                  ? sampled[sampled.length - 1]
                  : terminalGoalPose(priorSeg.goals().get(priorSeg.goals().size() - 1));
        } catch (RuntimeException ignored) {
          var goals = priorSeg.goals();
          entryPose = terminalGoalPose(goals.get(goals.size() - 1));
        }
      }
    }

    var sim =
        new PreviewSim(
            profile,
            clearance,
            DT_SECONDS,
            entryPose,
            request.disturbances(),
            diagnostics,
            request.sourceText(),
            true,
            checkCancelled);
    sim.applyStartOffsets();
    Pose2d nominalSegStart = entryPose;

    for (int segIdx = firstSegIdx; segIdx <= lastSegIdx; segIdx++) {
      checkCancelled.run();
      if (segIdx > firstSegIdx) {
        nominalSegStart = sim.pose;
      }
      NamedSegment namedSeg = extracted.segments().get(segIdx);
      AutoSegment segment = namedSeg.segment().forAlliance(alliance, FIELD_2026);
      var captured = capturedLines.get(namedSeg.authoredSegment());
      List<Integer> wpLines =
          captured != null
              ? captured
              : waypointLinesByField.getOrDefault(namedSeg.fieldName(), ImmutableList.of());
      if (wpLines.size() != segment.goals().size()) {
        wpLines = ImmutableList.of();
      }
      Integer segDeclLine =
          segIdx < segmentDescriptors.size()
                  && segmentDescriptors.get(segIdx).declarationStartLine() > 0
              ? segmentDescriptors.get(segIdx).declarationStartLine()
              : null;

      Trailblazer follower =
          new Trailblazer(
              () -> sim.simTime,
              profile.spec(),
              profile.calibration(),
              DT_SECONDS,
              Optional.of(clearance));
      follower.activate(segment, clearance);
      if (!sim.beginSegment(
          segment,
          segIdx,
          new PreviewSim.SegmentSource(wpLines, segDeclLine),
          nominalSegStart,
          follower)) {
        break;
      }
      while (sim.segmentElapsed() <= MAX_SEGMENT_SIM_SECONDS) {
        TickResult tick = sim.tick(segment.id(), segIdx);
        if (follower.atGoal()) {
          break;
        }
        sim.advance(tick.commandedFieldSpeeds());
      }
      sim.endSegment();
    }

    return buildResult(
        autoClass,
        request,
        profile,
        allianceName,
        effectiveScope,
        activeSegmentId,
        segmentDescriptors,
        entryPose,
        sim,
        startNs,
        null);
  }

  private static Object allocateWithoutConstructor(Class<?> clazz) throws Exception {
    Class<?> unsafeClass = Class.forName("sun.misc.Unsafe");
    Field theUnsafe = unsafeClass.getDeclaredField("theUnsafe");
    theUnsafe.setAccessible(true);
    Object unsafe = theUnsafe.get(null);
    Method allocateInstance = unsafeClass.getMethod("allocateInstance", Class.class);
    return allocateInstance.invoke(unsafe, clazz);
  }

  private static KeepoutSet buildKeepoutSet(FieldClearance clearance) {
    List<List<Translation2d>> rawPolys = clearance.keepouts();
    double margin = clearance.margin();
    List<KeepoutPolygon> hardPolygons = new ArrayList<>(rawPolys.size());
    List<KeepoutPolygon> marginPolygons = new ArrayList<>(rawPolys.size());

    for (int k = 0; k < rawPolys.size(); k++) {
      List<Translation2d> poly = rawPolys.get(k);
      String id = k < KEEPOUT_NAMES.size() ? KEEPOUT_NAMES.get(k) : "keepout-" + k;
      List<PointEntry> hardPts = new ArrayList<>(poly.size());
      for (Translation2d v : poly) {
        hardPts.add(new PointEntry(PreviewSchema.round6(v.getX()), PreviewSchema.round6(v.getY())));
      }
      hardPolygons.add(new KeepoutPolygon(id, hardPts));

      int n = poly.size();
      double[] nx = new double[n];
      double[] ny = new double[n];
      for (int i = 0; i < n; i++) {
        Translation2d a = poly.get(i);
        Translation2d b = poly.get((i + 1) % n);
        double ex = b.getX() - a.getX();
        double ey = b.getY() - a.getY();
        double len = Math.max(1e-9, Math.hypot(ex, ey));
        nx[i] = ey / len;
        ny[i] = -ex / len;
      }
      List<PointEntry> marginPts = new ArrayList<>(n);
      for (int i = 0; i < n; i++) {
        int prev = (i + n - 1) % n;
        double bisX = nx[prev] + nx[i];
        double bisY = ny[prev] + ny[i];
        double dot = 1.0 + nx[prev] * nx[i] + ny[prev] * ny[i];
        double scale = dot > 1e-3 ? margin / dot : margin;
        Translation2d v = poly.get(i);
        marginPts.add(
            new PointEntry(
                PreviewSchema.round6(v.getX() + bisX * scale),
                PreviewSchema.round6(v.getY() + bisY * scale)));
      }
      marginPolygons.add(new KeepoutPolygon(id + "-margin", marginPts));
    }
    return new KeepoutSet(PreviewSchema.round6(margin), hardPolygons, marginPolygons);
  }

  private static ExtractedAuto extractAuto(Class<?> autoClass, RobotProfile profile) {
    List<DiagnosticEntry> diagnostics = new ArrayList<>();
    Map<String, AutoSegment> staticSegmentsByField = new LinkedHashMap<>();
    Pose2d discoveredStartPose = null;

    for (Field field : autoClass.getDeclaredFields()) {
      if (!Modifier.isStatic(field.getModifiers())) {
        continue;
      }
      field.setAccessible(true);
      try {
        if (AutoSegment.class.isAssignableFrom(field.getType())) {
          Object val = field.get(null);
          if (val instanceof AutoSegment seg) {
            staticSegmentsByField.put(field.getName(), seg);
          }
        } else if (Pose2d.class.isAssignableFrom(field.getType()) && discoveredStartPose == null) {
          String name = field.getName().toUpperCase(Locale.ROOT);
          if (name.contains("START")) {
            Object val = field.get(null);
            if (val instanceof Pose2d pose) {
              discoveredStartPose = pose;
            }
          }
        }
      } catch (ReflectiveOperationException ignored) {

      }
    }

    List<NamedSegment> orderedSegments = new ArrayList<>();

    try {
      ClassLoader cl = autoClass.getClassLoader();
      Class<?> autoContextClass = Class.forName("frc.robot.autos.AutoContext", true, cl);
      Class<?> robotManagerClass = Class.forName("frc.robot.robot_manager.RobotManager", true, cl);
      Class<?> tbAutoBaseClass = Class.forName("frc.robot.autos.TrailblazerAuto", true, cl);
      if (tbAutoBaseClass.isAssignableFrom(autoClass)) {
        Constructor<?> autoCtor = autoClass.getDeclaredConstructor(autoContextClass);
        autoCtor.setAccessible(true);
        Object dummyRobot = allocateWithoutConstructor(robotManagerClass);
        Trailblazer dummyTb =
            new Trailblazer(() -> 0.0, profile.spec(), profile.calibration(), DT_SECONDS);
        Constructor<?> ctxCtor =
            autoContextClass.getDeclaredConstructor(
                robotManagerClass, Trailblazer.class, Alliance.class);
        ctxCtor.setAccessible(true);
        Object ctx = ctxCtor.newInstance(dummyRobot, dummyTb, Alliance.Blue);
        Object autoInstance = autoCtor.newInstance(ctx);

        Method startPoseMethod = tbAutoBaseClass.getDeclaredMethod("startPose");
        startPoseMethod.setAccessible(true);
        Object optPose = startPoseMethod.invoke(autoInstance);
        if (optPose instanceof Optional<?> opt
            && opt.isPresent()
            && opt.get() instanceof Pose2d p) {
          discoveredStartPose = p;
        }

        Field previewSegsField = tbAutoBaseClass.getDeclaredField("alliancePreviewSegments");
        previewSegsField.setAccessible(true);
        Object segListObj = previewSegsField.get(autoInstance);
        if (segListObj instanceof List<?> segList) {
          Set<String> matchedFields = new LinkedHashSet<>();
          for (Object item : segList) {
            if (item instanceof AutoSegment seg) {
              String matchedFieldName = null;
              for (Map.Entry<String, AutoSegment> entry : staticSegmentsByField.entrySet()) {
                if (!matchedFields.contains(entry.getKey())
                    && (Objects.equals(entry.getValue(), seg)
                        || entry.getValue().id().equals(seg.id()))) {
                  matchedFieldName = entry.getKey();
                  matchedFields.add(matchedFieldName);
                  break;
                }
              }
              if (matchedFieldName == null) {
                matchedFieldName = seg.id();
              }
              var authored = staticSegmentsByField.getOrDefault(matchedFieldName, seg);
              orderedSegments.add(new NamedSegment(matchedFieldName, seg, authored));
            }
          }
        }
      }
    } catch (Throwable ex) {

    }

    for (Map.Entry<String, AutoSegment> entry : staticSegmentsByField.entrySet()) {
      boolean alreadyPresent =
          orderedSegments.stream()
              .anyMatch(ns ->
                  ns.fieldName().equals(entry.getKey())
                      || ns.segment().id().equals(entry.getValue().id()));
      if (!alreadyPresent) {
        orderedSegments.add(new NamedSegment(entry.getKey(), entry.getValue()));
      }
    }

    if (orderedSegments.isEmpty()) {
      for (Method method : autoClass.getDeclaredMethods()) {
        if (Modifier.isStatic(method.getModifiers())
            && method.getParameterCount() == 0
            && AutoSegment.class.isAssignableFrom(method.getReturnType())) {
          method.setAccessible(true);
          try {
            Object val = method.invoke(null);
            if (val instanceof AutoSegment seg) {
              orderedSegments.add(new NamedSegment(method.getName(), seg));
            }
          } catch (ReflectiveOperationException ignored) {

          }
        }
      }
    }

    if (discoveredStartPose == null) {
      discoveredStartPose =
          new Pose2d(FieldUtil.BLUE_OUTPOST_TRENCH_CENTER.getTranslation(), Rotation2d.k180deg);
    }

    if (orderedSegments.isEmpty()) {
      diagnostics.add(
          new DiagnosticEntry(
              "WARNING",
              "NO_SEGMENTS_DEFINED",
              "NO_SEGMENTS_DEFINED " + autoClass.getSimpleName(),
              null,
              null,
              null,
              null));
    }

    return new ExtractedAuto(discoveredStartPose, orderedSegments, diagnostics);
  }

  private static Rotation2d resolveHeadingTarget(
      HeadingPlan hp, Goal goal, PathBuilder.Path builtPath, int goalIndexInSeg) {
    if (hp.target() instanceof HeadingPlan.Target.Fixed fixed) {
      return fixed.angle();
    }
    if (hp.target() instanceof HeadingPlan.Target.Point aim) {
      Translation2d pos = goal.pose().getTranslation();
      Translation2d delta = aim.target().minus(pos);
      if (delta.getNorm() > 1e-6) {
        return Rotation2d.fromRadians(
            MathUtil.angleModulus(
                Math.atan2(delta.getY(), delta.getX()) - aim.mechanismOffset().getRadians()));
      }
      return goal.pose().getRotation();
    }
    if (hp.target() instanceof HeadingPlan.Target.Travel) {
      double anchor =
          goalIndexInSeg < builtPath.anchors().size()
              ? builtPath.anchors().get(goalIndexInSeg)
              : builtPath.length();
      var sample = builtPath.sample(anchor);
      if (sample.tangent().getNorm() > 1e-6) {
        return sample.tangent().getAngle();
      }
    }
    return goal.pose().getRotation();
  }

  private static Pose2d terminalGoalPose(Goal terminal) {
    if (terminal.heading() != null) {
      if (terminal.heading().target() instanceof HeadingPlan.Target.Fixed fixed) {
        return new Pose2d(terminal.pose().getTranslation(), fixed.angle());
      }
      if (terminal.heading().target() instanceof HeadingPlan.Target.Point aim) {
        Translation2d delta = aim.target().minus(terminal.pose().getTranslation());
        if (delta.getNorm() > 1e-6) {
          Rotation2d rot =
              Rotation2d.fromRadians(
                  MathUtil.angleModulus(
                      Math.atan2(delta.getY(), delta.getX()) - aim.mechanismOffset().getRadians()));
          return new Pose2d(terminal.pose().getTranslation(), rot);
        }
      }
    }
    return terminal.pose();
  }

  /** Packages a finished simulation as a {@link PreviewResult}. */
  static PreviewResult buildResult(
      Class<?> autoClass,
      PreviewRequest request,
      RobotProfile profile,
      String allianceName,
      String scope,
      String activeSegmentId,
      List<SegmentDescriptor> segmentDescriptors,
      Pose2d startPose,
      PreviewSim sim,
      long startNs,
      PreviewSchema.@Nullable AlignSummary align) {
    sim.finish();
    String dominantLimiter = "TOP_SPEED";
    int bestCount = 0;
    for (Map.Entry<LimitingFactor, Integer> e : sim.limiterCounts.entrySet()) {
      if (e.getValue() > bestCount) {
        bestCount = e.getValue();
        dominantLimiter = e.getKey().name();
      }
    }

    KeepoutSet keepoutSet = buildKeepoutSet(sim.clearance);
    double resolvedMinClearance =
        Double.isFinite(sim.minClearanceMeters)
            ? sim.minClearanceMeters
            : sim.clearance.clearance(startPose);
    double totalMs = request.compileMs() + (System.nanoTime() - startNs) / 1_000_000.0;

    return new PreviewResult(
        PreviewSchema.SCHEMA_VERSION,
        autoClass.getName(),
        scope,
        activeSegmentId,
        segmentDescriptors,
        profile.id(),
        allianceName,
        request.seed(),
        PreviewSchema.round6(sim.simTime),
        new PhaseTimings(
            PreviewSchema.round6(request.compileMs()),
            PreviewSchema.round6(sim.planMs),
            PreviewSchema.round6(sim.simMs),
            PreviewSchema.round6(totalMs)),
        request.buildIdentity(),
        new RobotFootprint(
            PreviewSchema.round6(profile.wheelBaseMeters()),
            PreviewSchema.round6(profile.trackWidthMeters()),
            PreviewSchema.round6(profile.bumperHalfLengthMeters()),
            PreviewSchema.round6(profile.bumperHalfWidthMeters()),
            PreviewSchema.round6(profile.bumperHalfLengthMeters() * 2.0),
            PreviewSchema.round6(profile.bumperHalfWidthMeters() * 2.0),
            PreviewSchema.round6(profile.intakeExtensionMeters()),
            PreviewSchema.round6(
                profile.bumperHalfLengthMeters() + profile.intakeExtensionMeters())),
        toPoseEntry(startPose),
        sim.waypoints,
        new MathPathEntry(
            PreviewSchema.round6(sim.cumulativeLength),
            sim.mathPieces,
            sim.mathAnchors,
            sim.sampledMathPoses),
        keepoutSet,
        sim.trajectory,
        sim.passedMarkers,
        sim.headingArrivals,
        dominantLimiter,
        PreviewSchema.round6(sim.minSlowdownRatio),
        sim.diagnostics,
        sim.appliedDisturbances,
        sim.replannedPaths,
        sim.relatchCount,
        PreviewSchema.round6(resolvedMinClearance),
        PreviewSchema.round6(sim.maxCrossTrackErrorMeters),
        sim.stateSpans,
        align);
  }

  static WaypointEntry buildWaypointEntry(
      int globalIndex,
      String segmentId,
      int segmentIndex,
      int goalIndexInSeg,
      Goal goal,
      PathBuilder.Path builtPath,
      double closestPassMeters,
      @Nullable WaypointSpan sourceSpan) {
    double withinMeters =
        goal.passType() == Goal.PassType.STOP
            ? goal.finishTolerance().positionMeters()
            : goal.withinMeters();

    boolean hasHeadingTarget = false;
    Double targetHeadingRadians = null;
    Double targetHeadingDegrees = null;
    Double headingToleranceRadians = null;
    Double headingToleranceDegrees = null;
    boolean explicitHeadingTolerance = false;
    String gatePolicy = "NONE";
    String turnDirection = "NONE";
    double anchorOffsetMeters = 0.0;

    HeadingPlan hp = goal.heading();
    if (hp != null) {
      hasHeadingTarget = true;
      gatePolicy = hp.gate().name();
      turnDirection = hp.direction().name();
      anchorOffsetMeters = hp.offsetMeters();
      explicitHeadingTolerance = hp.explicitTolerance();

      Rotation2d targetRot = resolveHeadingTarget(hp, goal, builtPath, goalIndexInSeg);
      targetHeadingRadians = PreviewSchema.round6(targetRot.getRadians());
      targetHeadingDegrees = PreviewSchema.round6(targetRot.getDegrees());

      if (hp.explicitTolerance() || hp.gate() == HeadingPlan.GatePolicy.HARD) {
        headingToleranceRadians = PreviewSchema.round6(hp.toleranceRadians());
        headingToleranceDegrees = PreviewSchema.round6(Math.toDegrees(hp.toleranceRadians()));
      } else if (goal.passType() == Goal.PassType.STOP) {
        headingToleranceRadians = PreviewSchema.round6(goal.finishTolerance().headingRadians());
        headingToleranceDegrees =
            PreviewSchema.round6(Math.toDegrees(goal.finishTolerance().headingRadians()));
      }
    } else if (goal.passType() == Goal.PassType.STOP) {
      hasHeadingTarget = true;
      gatePolicy = "SOFT";
      turnDirection = "SHORTEST";
      Rotation2d stopRot = goal.pose().getRotation();
      targetHeadingRadians = PreviewSchema.round6(stopRot.getRadians());
      targetHeadingDegrees = PreviewSchema.round6(stopRot.getDegrees());
      headingToleranceRadians = PreviewSchema.round6(goal.finishTolerance().headingRadians());
      headingToleranceDegrees =
          PreviewSchema.round6(Math.toDegrees(goal.finishTolerance().headingRadians()));
    }

    return new WaypointEntry(
        globalIndex,
        segmentId,
        segmentIndex,
        "goal-" + goalIndexInSeg,
        goal.passType().name(),
        PreviewSchema.round6(goal.pose().getX()),
        PreviewSchema.round6(goal.pose().getY()),
        PreviewSchema.round6(withinMeters),
        hasHeadingTarget,
        targetHeadingRadians,
        targetHeadingDegrees,
        headingToleranceRadians,
        headingToleranceDegrees,
        explicitHeadingTolerance,
        gatePolicy,
        turnDirection,
        PreviewSchema.round6(anchorOffsetMeters),
        goal.marker() != null ? goal.marker().name() : null,
        PreviewSchema.round6(closestPassMeters),
        sourceSpan != null ? sourceSpan.startLine() : null,
        sourceSpan != null ? sourceSpan.endLine() : null);
  }

  static PoseEntry toPoseEntry(Pose2d pose) {
    return new PoseEntry(
        PreviewSchema.round6(pose.getX()),
        PreviewSchema.round6(pose.getY()),
        PreviewSchema.round6(pose.getRotation().getRadians()),
        PreviewSchema.round6(pose.getRotation().getDegrees()));
  }

  private PreviewRunner() {}
}
