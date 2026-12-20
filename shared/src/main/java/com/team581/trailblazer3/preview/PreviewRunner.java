package com.team581.trailblazer3.preview;

import static java.util.Objects.requireNonNull;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Goal;
import com.team581.trailblazer3.HeadingPlan;
import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.TickResult.LimitingFactor;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.field.Field2025;
import com.team581.trailblazer3.field.Field2026;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.FieldGeometry;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.PathBuilder;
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
import com.team581.util.FieldUtil;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.lang.reflect.Field;
import java.lang.reflect.Method;
import java.lang.reflect.Modifier;
import java.util.ArrayList;
import java.util.IdentityHashMap;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.function.DoubleFunction;
import org.jspecify.annotations.Nullable;

/**
 * Shared desktop preview runner executing the exact robot {@link PathBuilder} and closed-loop
 * {@link Follower} in single-segment or whole-auto mode across {@code Blue}/{@code Red} alliances
 * and robot configurations ({@code 581}, {@code 9991}, {@code 9981}).
 */
@SuppressWarnings("EmptyCatch")
public final class PreviewRunner {
  /** A field the preview can run on: its name for the webview, geometry, and keepouts. */
  public record PreviewField(
      String name, FieldGeometry geometry, DoubleFunction<FieldClearance> clearance) {
    static final PreviewField FIELD_2026 =
        new PreviewField("2026", Field2026.FIELD_2026, Field2026::clearance);
    static final PreviewField FIELD_2025 =
        new PreviewField("2025", Field2025.FIELD_2025, Field2025::clearance);
  }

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
      PreviewSchema.AlignOptions align,
      DriveProfile expectedProfile,
      @Nullable DriveProfile simProfile) {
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
        List<DisturbanceEvent> disturbances,
        PreviewSchema.AlignOptions align) {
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
          align,
          DriveProfile.NONE,
          null);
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
      expectedProfile = expectedProfile == null ? DriveProfile.NONE : expectedProfile;
    }
  }

  /**
   * Robot drivetrain, wheel c-c, bumper, and 2026 max intake extension configuration for a team
   * number. The bumper is outside to outside, front to back ({@code bumperLengthMeters}) and side
   * to side ({@code bumperWidthMeters}). It is only drawn; obstacles are checked with the clearance
   * size.
   */
  public record RobotProfile(
      String id,
      TrailblazerConfig config,
      double wheelBaseMeters,
      double trackWidthMeters,
      double bumperLengthMeters,
      double bumperWidthMeters,
      double intakeExtensionMeters,
      double clearanceHalfSizeMeters,
      TrailblazerConfig simConfig) {
    /**
     * {@code config} is what Trailblazer expects; {@code simConfig} is how the preview's drivetrain
     * moves. This constructor makes them the same.
     */
    public RobotProfile(
        String id,
        TrailblazerConfig config,
        double wheelBaseMeters,
        double trackWidthMeters,
        double bumperLengthMeters,
        double bumperWidthMeters,
        double intakeExtensionMeters,
        double clearanceHalfSizeMeters) {
      this(
          id,
          config,
          wheelBaseMeters,
          trackWidthMeters,
          bumperLengthMeters,
          bumperWidthMeters,
          intakeExtensionMeters,
          clearanceHalfSizeMeters,
          config);
    }

    /**
     * This robot with Trailblazer expecting {@code expected} and the preview moving like {@code
     * simulated}, both applied to the robot's own numbers. A null {@code simulated} moves like
     * {@code expected}.
     */
    public RobotProfile withProfiles(DriveProfile expected, @Nullable DriveProfile simulated) {
      var expectedConfig = expected.applyTo(config);
      var simulatedConfig = simulated == null ? expectedConfig : simulated.applyTo(config);
      return new RobotProfile(
          id,
          expectedConfig,
          wheelBaseMeters,
          trackWidthMeters,
          bumperLengthMeters,
          bumperWidthMeters,
          intakeExtensionMeters,
          clearanceHalfSizeMeters,
          simulatedConfig);
    }
  }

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

  /** Builds the 2026 field clearance model for the given robot profile and alliance. */
  public static FieldClearance buildClearance(RobotProfile profile, Alliance alliance) {
    return Field2026.clearance(profile.clearanceHalfSizeMeters()).forAlliance(alliance);
  }

  /** Returns the {@link RobotProfile} for {@code 581}, {@code 9991}, or {@code 9981}. */
  public static RobotProfile robotProfile(String robotConfigId) {
    // Not measured: wheel center-to-center plus 3 inches of bumper per side.
    double unmeasuredBumperPadding = 2 * Units.inchesToMeters(3.0);
    double maxIntakeExt2026 = Units.inchesToMeters(11.8);
    double clearanceHalfSize = Units.inchesToMeters(35.0 / 2.0);
    return switch (robotConfigId == null ? "581" : robotConfigId.trim()) {
      case "9991" -> {
        double modX = Units.inchesToMeters(10.0);
        double modY = Units.inchesToMeters(12.0);
        yield new RobotProfile(
            "9991",
            TrailblazerConfig.OFFSEASON_BOT,
            modX * 2.0,
            modY * 2.0,
            modX * 2.0 + unmeasuredBumperPadding,
            modY * 2.0 + unmeasuredBumperPadding,
            maxIntakeExt2026,
            clearanceHalfSize);
      }
      case "9981" -> {
        double modX = Units.inchesToMeters(11.0);
        double modY = Units.inchesToMeters(11.75);
        yield new RobotProfile(
            "9981",
            TrailblazerConfig.NEW_MEMBER_BOT,
            modX * 2.0,
            modY * 2.0,
            modX * 2.0 + unmeasuredBumperPadding,
            modY * 2.0 + unmeasuredBumperPadding,
            maxIntakeExt2026,
            clearanceHalfSize);
      }
      default -> {
        double modX = Units.inchesToMeters(11.0);
        double modY = Units.inchesToMeters(11.75);
        yield new RobotProfile(
            "581",
            TrailblazerConfig.COMP_BOT,
            modX * 2.0,
            modY * 2.0,
            // Measured bumper to bumper; doglog.jsonc's "581 Comp Bot" dimensions must match.
            0.8312,
            0.8817,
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
    RobotProfile profile = robotProfile(request);
    FieldClearance clearance = buildClearance(profile, alliance);

    var capturedLines = new IdentityHashMap<AutoSegment, List<Integer>>();
    var sequences =
        AutoSegment.Builder.captureGoalSources(
            autoClass.getName(),
            capturedLines::put,
            () -> LiveStartPreview.extractSequences(autoClass));
    if (!sequences.isEmpty()) {
      return LiveStartPreview.run(
          autoClass, request, checkCancelled, sequences, capturedLines, startNs);
    }
    ExtractedAuto extracted =
        AutoSegment.Builder.captureGoalSources(
            autoClass.getName(), capturedLines::put, () -> extractAuto(autoClass));
    List<DiagnosticEntry> diagnostics = new ArrayList<>(extracted.diagnostics());

    List<Map.Entry<String, String>> knownPairs = new ArrayList<>();
    for (NamedSegment ns : extracted.segments()) {
      knownPairs.add(Map.entry(ns.fieldName(), ns.segment().id()));
    }
    List<SegmentDescriptor> segmentDescriptors =
        SourceSpanAnalyzer.analyze(request.sourceText(), knownPairs).stream()
            .map(descriptor ->
                extracted.segments().stream()
                    .filter(ns -> ns.segment().id().equals(descriptor.id()))
                    .findFirst()
                    .map(ns -> descriptor.withLimits(ns.segment().limits().describe()))
                    .orElse(descriptor))
            .toList();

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
                  profile.config().carpet().maxBrakingDeceleration());
          Pose2d[] sampled =
              Follower.sampleSegmentPoses(entryPose, priorPath, priorSeg.goals(), 0.10);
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

      var follower = new Follower(profile.config(), DT_SECONDS);
      follower.activate(segment);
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
        "2026",
        null);
  }

  private static KeepoutSet buildKeepoutSet(FieldClearance clearance) {
    List<List<Translation2d>> rawPolys = clearance.keepouts();
    double margin = clearance.margin();
    List<KeepoutPolygon> hardPolygons = new ArrayList<>(rawPolys.size());
    List<KeepoutPolygon> marginPolygons = new ArrayList<>(rawPolys.size());

    for (int k = 0; k < rawPolys.size(); k++) {
      List<Translation2d> poly = rawPolys.get(k);
      String id = clearance.name(k);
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

  private static ExtractedAuto extractAuto(Class<?> autoClass) {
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

    // Static AutoSegment fields, in the order the auto declares them.
    List<NamedSegment> orderedSegments = new ArrayList<>();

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

  /** Builds a field's clearance model for the given robot profile and alliance. */
  static FieldClearance buildClearance(
      RobotProfile profile, Alliance alliance, PreviewField field) {
    return field.clearance().apply(profile.clearanceHalfSizeMeters()).forAlliance(alliance);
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
      String fieldName,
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
            PreviewSchema.round6(profile.bumperLengthMeters() / 2.0),
            PreviewSchema.round6(profile.bumperWidthMeters() / 2.0),
            PreviewSchema.round6(profile.bumperLengthMeters()),
            PreviewSchema.round6(profile.bumperWidthMeters()),
            PreviewSchema.round6(profile.intakeExtensionMeters()),
            PreviewSchema.round6(
                profile.bumperLengthMeters() / 2.0 + profile.intakeExtensionMeters()),
            profile.config().robot().modulePositionsMeters().stream()
                .map(p -> PreviewSchema.round6List(new double[] {p.getX(), p.getY()}))
                .toList()),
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
        fieldName,
        align,
        sim.moduleAuditFailures,
        sim.clips);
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

  /**
   * The field a class runs on: 2025 when it declares a static {@code FieldGeometry} equal to {@link
   * Field2025#FIELD_2025}, otherwise 2026.
   */
  static PreviewField fieldFor(Class<?> cls) {
    for (Field field : cls.getDeclaredFields()) {
      if (Modifier.isStatic(field.getModifiers()) && field.getType() == FieldGeometry.class) {
        try {
          field.setAccessible(true);
          if (Field2025.FIELD_2025.equals(field.get(null))) {
            return PreviewField.FIELD_2025;
          }
        } catch (ReflectiveOperationException ignored) {
          // Fall back to 2026.
        }
      }
    }
    return PreviewField.FIELD_2026;
  }

  /** The request's robot, with the drivetrain profiles it asks for. */
  static RobotProfile robotProfile(PreviewRequest request) {
    return robotProfile(request.robotConfigId())
        .withProfiles(request.expectedProfile(), request.simProfile());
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
