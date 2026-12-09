package com.team581.trailblazer3.preview;

import static java.nio.charset.StandardCharsets.UTF_8;
import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatThrownBy;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertThrows;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.preview.ClasspathManifestManager.ClasspathManifest;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.DisturbanceEvent;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.SegmentDescriptor;
import com.team581.trailblazer3.preview.PreviewSchema.WaypointEntry;
import com.team581.trailblazer3.preview.WarmPreviewWorker.WorkerResponse;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import java.util.Map;
import java.util.Optional;
import java.util.concurrent.CancellationException;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.io.TempDir;

final class PreviewTest {
  public static final class DiagnosticCornerAuto {
    public static final Pose2d START = new Pose2d(2.0, 2.0, Rotation2d.kZero);

    public static final AutoSegment SHARP_CORNER_SEGMENT =
        Trailblazer.segment("sharp-corner")
            .through(new Translation2d(4.0, 2.0))
            .within(0.30)
            .through(new Translation2d(2.2, 2.25))
            .within(0.30)
            .stopAt(new Pose2d(3.0, 2.5, Rotation2d.kZero))
            .build();
  }

  public static final class SampleTwoCycleAuto {
    public enum Marker {
      INTAKE_READY,
      SCORE_READY
    }

    public static final Pose2d START = new Pose2d(2.0, 2.0, Rotation2d.fromDegrees(0.0));

    public static final AutoSegment CYCLE_1_SEGMENT =
        Trailblazer.segment("cycle-1")
            .through(new Translation2d(3.2, 2.0))
            .within(0.35)
            .through(new Pose2d(4.0, 2.6, Rotation2d.fromDegrees(-115.0)))
            .within(0.30)
            .headingTolerance(25.0)
            .mark(Marker.INTAKE_READY)
            .stopAt(new Pose2d(4.8, 2.6, Rotation2d.fromDegrees(45.0)))
            .mark(Marker.SCORE_READY)
            .build();

    public static final AutoSegment CYCLE_2_SEGMENT =
        Trailblazer.segment("cycle-2")
            .through(new Translation2d(5.4, 2.2))
            .within(0.25)
            .stopAt(new Pose2d(6.0, 2.0, Rotation2d.fromDegrees(90.0)))
            .build();
  }

  private static final ObjectMapper MAPPER = new ObjectMapper();

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void classpathManifestCachesInUnder100msAndInvalidatesOnBuildFileChange(@TempDir Path tempDir)
      throws IOException {
    Path buildGradle = tempDir.resolve("build.gradle");
    Path settingsGradle = tempDir.resolve("settings.gradle");
    Files.writeString(buildGradle, "// v1\n", UTF_8);
    Files.writeString(settingsGradle, "rootProject.name = 'test'\n", UTF_8);
    Path dummyClasses = tempDir.resolve("classes");
    Files.createDirectories(dummyClasses);

    ClasspathManifest written =
        ClasspathManifestManager.writeManifest(
            tempDir, ImmutableList.of(dummyClasses.toString()), "", ImmutableList.of());
    assertThat(written.buildFilesHash()).isNotNull();

    long t0 = System.nanoTime();
    Optional<ClasspathManifest> loaded = ClasspathManifestManager.loadIfValid(tempDir);
    double loadMs = (System.nanoTime() - t0) / 1_000_000.0;
    assertThat(loaded).isPresent();
    assertThat(loadMs).isLessThan(100.0);

    Files.writeString(buildGradle, "// v2 modified\n", UTF_8);
    assertThat(ClasspathManifestManager.loadIfValid(tempDir)).isEmpty();
  }

  @Test
  void disabledDisturbancesProduceZeroDeltaAndPushOrVisionJumpTriggerRecovery() {
    var baselineReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));
    PreviewResult baseline = PreviewRunner.run(SampleTwoCycleAuto.class, baselineReq, () -> {});

    var disabledPush =
        new DisturbanceEvent(
            "d-off", false, "PUSH", "FIELD", 0.5, 0.25, 0.5, 0.5, 10.0, 1.5, 1.5, 30.0, false);
    var disabledReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(disabledPush));
    PreviewResult withDisabled = PreviewRunner.run(SampleTwoCycleAuto.class, disabledReq, () -> {});

    assertEquals(baseline.totalDurationSeconds(), withDisabled.totalDurationSeconds(), 1e-9);
    assertEquals(baseline.trajectory().size(), withDisabled.trajectory().size());
    assertEquals(0, withDisabled.appliedDisturbances().size());
    assertEquals(0, withDisabled.relatchCount());

    var activePush =
        new DisturbanceEvent(
            "d-push", true, "PUSH", "ROBOT", 0.40, 0.30, 0.0, 0.65, 0.0, -0.8, 2.2, 25.0, false);
    var pushReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(activePush));
    PreviewResult pushed = PreviewRunner.run(SampleTwoCycleAuto.class, pushReq, () -> {});

    assertThat(pushed.appliedDisturbances()).hasSize(1);
    assertEquals("PUSH", pushed.appliedDisturbances().get(0).kind());
    assertThat(pushed.maxCrossTrackErrorMeters()).isGreaterThan(0.30);
    assertEquals(0, pushed.relatchCount());
    assertThat(pushed.replannedPaths()).isEmpty();
    assertThat(pushed.passedMarkers()).extracting(m -> m.marker()).contains("SCORE_READY");

    var visionJump =
        new DisturbanceEvent(
            "d-jump",
            true,
            "VISION_JUMP",
            "FIELD",
            0.50,
            0.0,
            0.25,
            0.35,
            15.0,
            0.0,
            0.0,
            0.0,
            true);
    var jumpReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(visionJump));
    PreviewResult jumped = PreviewRunner.run(SampleTwoCycleAuto.class, jumpReq, () -> {});

    assertThat(jumped.appliedDisturbances()).hasSize(1);
    assertEquals("VISION_JUMP", jumped.appliedDisturbances().get(0).kind());
    assertEquals(0, jumped.relatchCount());
    assertThat(jumped.replannedPaths()).isEmpty();
    assertThat(jumped.passedMarkers()).extracting(m -> m.marker()).contains("SCORE_READY");

    var startOffset =
        new DisturbanceEvent(
            "d-start",
            true,
            "START_OFFSET",
            "FIELD",
            0.0,
            0.0,
            -0.15,
            0.20,
            12.0,
            0.0,
            0.0,
            0.0,
            false);
    var startReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(startOffset));
    PreviewResult offsetResult = PreviewRunner.run(SampleTwoCycleAuto.class, startReq, () -> {});

    assertThat(offsetResult.appliedDisturbances()).hasSize(1);
    assertEquals(2.0, offsetResult.startPose().x(), 1e-6);
    assertEquals(1.85, offsetResult.trajectory().get(0).x(), 1e-6);
    assertEquals(2.20, offsetResult.trajectory().get(0).y(), 1e-6);
    assertThat(offsetResult.replannedPaths()).isNotEmpty();

    var rotateJump =
        new DisturbanceEvent(
            "d-rot90",
            true,
            "VISION_JUMP",
            "FIELD",
            0.50,
            0.0,
            0.0,
            0.0,
            90.0,
            0.0,
            0.0,
            0.0,
            false);
    var rotReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(rotateJump));
    PreviewResult rotResult = PreviewRunner.run(SampleTwoCycleAuto.class, rotReq, () -> {});
    var preJump =
        rotResult.trajectory().stream()
            .filter(s -> Math.abs(s.timestampSeconds() - 0.48) < 1e-6)
            .findFirst()
            .orElseThrow();
    var atJump =
        rotResult.trajectory().stream()
            .filter(s -> Math.abs(s.timestampSeconds() - 0.50) < 1e-6)
            .findFirst()
            .orElseThrow();
    assertThat(preJump.vxMetersPerSec()).isGreaterThan(1.0);
    assertThat(Math.abs(preJump.vyMetersPerSec())).isLessThan(0.1);
    assertThat(Math.abs(atJump.vxMetersPerSec())).isLessThan(0.1);
    assertThat(atJump.vyMetersPerSec()).isGreaterThan(1.0);
    assertThat(rotResult.passedMarkers()).extracting(m -> m.marker()).contains("SCORE_READY");
  }

  @Test
  void recordsTopLevelDiagnosticsForNearReversalCorners() {
    var req =
        new PreviewRequest(
            DiagnosticCornerAuto.class.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));
    PreviewResult res = PreviewRunner.run(DiagnosticCornerAuto.class, req, () -> {});
    assertThat(res.diagnostics())
        .anyMatch(d -> "WARNING".equals(d.severity()) && "NEAR_REVERSAL_CORNER".equals(d.code()));
  }

  @Test
  void schemaRejectsUnsupportedSchemaVersionAndRoundTripsValidPayload() {
    var req =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            1.0,
            new BuildIdentity("src-hash", "cp-hash", 1000L));
    PreviewResult result = PreviewRunner.run(SampleTwoCycleAuto.class, req, () -> {});
    String json = PreviewSchema.toJson(result);
    PreviewResult decoded = PreviewSchema.fromJson(json);

    assertEquals(PreviewSchema.SCHEMA_VERSION, decoded.schemaVersion());
    assertEquals("SEGMENT", decoded.scope());
    assertEquals("cycle-1", decoded.activeSegmentId());
    assertEquals("Blue", decoded.alliance());
    assertEquals("581", decoded.robotConfigId());
    assertThat(decoded.totalDurationSeconds()).isGreaterThan(0.1);
    assertEquals(22.0 * 0.0254, decoded.robotFootprint().wheelBaseMeters(), 1e-5);
    assertEquals(23.5 * 0.0254, decoded.robotFootprint().trackWidthMeters(), 1e-5);
    assertEquals(0.8312, decoded.robotFootprint().bumperLengthMeters(), 1e-5);
    assertEquals(0.8817, decoded.robotFootprint().bumperWidthMeters(), 1e-5);
    assertEquals(11.8 * 0.0254, decoded.robotFootprint().intakeExtensionMeters(), 1e-5);
    assertEquals(
        0.8312 / 2 + 11.8 * 0.0254, decoded.robotFootprint().frontIntakeExtentMeters(), 1e-5);
    assertThat(decoded.robotFootprint().modulePositionsMeters()).hasSize(4);
    assertThat(decoded.trajectory().get(0).commandedModules()).hasSize(8);
    assertThat(decoded.trajectory().get(0).achievedModules()).hasSize(8);

    String badVersionJson =
        json.replace("\"schemaVersion\":" + PreviewSchema.SCHEMA_VERSION, "\"schemaVersion\":999");
    IllegalArgumentException ex =
        assertThrows(IllegalArgumentException.class, () -> PreviewSchema.fromJson(badVersionJson));
    assertThat(ex.getMessage()).contains("Unsupported schemaVersion 999");
  }

  @Test
  void secondSegmentSeedsStartPoseFromFirstSegmentTerminalPoseAndRunsUnder50ms() {
    var seg2Req =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-2",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));

    long t0 = System.nanoTime();
    PreviewResult seg2 = PreviewRunner.run(SampleTwoCycleAuto.class, seg2Req, () -> {});
    double elapsedMs = (System.nanoTime() - t0) / 1_000_000.0;

    assertEquals(4.8, seg2.startPose().x(), 1e-4);
    assertEquals(2.6, seg2.startPose().y(), 1e-4);
    assertEquals(45.0, seg2.startPose().headingDegrees(), 1e-3);
    assertThat(elapsedMs).isLessThan(50.0);

    for (String robotId : ImmutableList.of("581", "9991", "9981")) {
      var wholeReq =
          new PreviewRequest(
              SampleTwoCycleAuto.class.getName(),
              "WHOLE_AUTO",
              null,
              0,
              null,
              "Blue",
              robotId,
              581L,
              "",
              0.0,
              new BuildIdentity("src", "cp", 1L));
      PreviewResult whole = PreviewRunner.run(SampleTwoCycleAuto.class, wholeReq, () -> {});
      assertEquals("WHOLE_AUTO", whole.scope());
      assertEquals(5, whole.waypoints().size());
      assertThat(whole.trajectory()).isNotEmpty();
      assertThat(whole.passedMarkers())
          .extracting(m -> m.marker())
          .contains("INTAKE_READY", "SCORE_READY");
    }
  }

  @Test
  void sourceSpanAnalyzerMapsDeclarationsHelpersAndStatesToSegments() {
    String source =
        """
        package frc.robot.autos;
        public final class ExampleAuto {
          enum State { CYCLE_1, CYCLE_2, DONE }
          static final AutoSegment CYCLE_1_SEGMENT =
              finishCycle(Trailblazer.segment("cycle-1")
                  .through(1.0, 2.0).within(0.30));
          static final AutoSegment CYCLE_2_SEGMENT =
              finishCycle(onlyCycle2("cycle-2")
                  .through(2.0, 3.0).within(0.30));
          private static AutoSegment finishCycle(AutoSegment.Builder b) {
            return b.stopAt(4.0, 4.0, 0.0).build();
          }
          private static AutoSegment.Builder onlyCycle2(String id) {
            return Trailblazer.segment(id).through(1.5, 2.5).within(0.25);
          }
          protected void afterTransition(State s) {
            switch (s) {
              case CYCLE_1 -> {
                drive(CYCLE_1_SEGMENT);
              }
              case CYCLE_2 -> {
                drive(CYCLE_2_SEGMENT);
              }
              case DONE -> stopDriving();
            }
          }
        }
        """;
    List<SegmentDescriptor> descriptors =
        SourceSpanAnalyzer.analyze(
            source,
            ImmutableList.of(
                Map.entry("CYCLE_1_SEGMENT", "cycle-1"), Map.entry("CYCLE_2_SEGMENT", "cycle-2")));
    assertEquals(2, descriptors.size());

    assertEquals(
        Optional.of("cycle-1"), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 5, null));

    assertEquals(
        Optional.of("cycle-2"), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 8, null));

    assertEquals(
        Optional.of("cycle-2"), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 14, null));

    assertEquals(
        Optional.of("cycle-1"), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 19, null));

    assertEquals(
        Optional.of("cycle-2"), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 22, null));

    assertEquals(Optional.empty(), SourceSpanAnalyzer.resolveSegmentAtCursor(descriptors, 2, null));
  }

  @Test
  void warmWorkerCachesOverlayCompileAndRunsJsonDisturbances() throws Exception {
    Path workspace = Path.of("").toAbsolutePath().normalize();
    if (!Files.exists(workspace.resolve("settings.gradle")) && workspace.getParent() != null) {
      workspace = workspace.getParent();
    }
    WarmPreviewWorker worker = new WarmPreviewWorker(workspace);

    String source =
        """
        package frc.robot.autos;
        import com.team581.trailblazer3.AutoSegment;
        import com.team581.trailblazer3.Trailblazer;
        import edu.wpi.first.math.geometry.Pose2d;
        import edu.wpi.first.math.geometry.Rotation2d;
        public final class WarmCacheDisturbanceTestAuto {
          public static final Pose2d START = new Pose2d(2.0, 2.0, Rotation2d.kZero);
          public static final AutoSegment SEG_A =
              Trailblazer.segment("seg-a").stopAt(4.5, 2.0, 0.0).build();
        }
        """;

    var req1 = MAPPER.createObjectNode();
    req1.put("autoClass", "frc.robot.autos.WarmCacheDisturbanceTestAuto");
    req1.put("sourceContent", source);
    req1.put("scope", "WHOLE_AUTO");
    req1.put("alliance", "Blue");
    req1.put("robotConfigId", "581");
    WorkerResponse resp1 = worker.executeRequest("cache-1", req1, () -> {});
    assertThat(resp1.ok()).isTrue();
    assertThat(resp1.result()).isNotNull();
    assertThat(resp1.result().phaseTimings().compileMs()).isPositive();

    var req2 = req1.deepCopy();
    var arr = req2.putArray("disturbances");
    var pushNode = arr.addObject();
    pushNode.put("id", "p1");
    pushNode.put("enabled", true);
    pushNode.put("kind", "PUSH");
    pushNode.put("frame", "FIELD");
    pushNode.put("timestampSeconds", 0.35);
    pushNode.put("durationSeconds", 0.24);
    pushNode.put("dxMeters", 0.0);
    pushNode.put("dyMeters", 0.45);
    pushNode.put("dThetaDegrees", 0.0);
    pushNode.put("dvxMetersPerSec", -0.5);
    pushNode.put("dvyMetersPerSec", 1.5);
    pushNode.put("dOmegaDegreesPerSec", 0.0);
    pushNode.put("triggerRelatch", false);

    WorkerResponse resp2 = worker.executeRequest("cache-2", req2, () -> {});
    assertThat(resp2.ok()).isTrue();
    assertThat(resp2.result()).isNotNull();
    assertEquals(0.0, resp2.result().phaseTimings().compileMs(), 1e-9);
    assertThat(resp2.result().appliedDisturbances()).hasSize(1);
    assertThat(resp2.result().maxCrossTrackErrorMeters()).isGreaterThan(0.30);
  }

  @Test
  void warmWorkerOverlayCompilesReloadsEditedStaticSegmentAndHandlesCompileErrorsAndCancellation(
      @TempDir Path tempDir) throws Exception {
    Files.writeString(tempDir.resolve("build.gradle"), "// test", UTF_8);
    String sysCp = System.getProperty("java.class.path", "");
    ClasspathManifestManager.writeManifest(
        tempDir,
        List.of(sysCp.split(java.util.regex.Pattern.quote(java.io.File.pathSeparator))),
        System.getProperty("java.library.path", ""),
        ImmutableList.of());

    WarmPreviewWorker worker = new WarmPreviewWorker(tempDir);
    String sourceV1 =
        """
        package frc.robot.autos;
        import com.team581.trailblazer3.AutoSegment;
        import com.team581.trailblazer3.Trailblazer;
        import edu.wpi.first.math.geometry.Pose2d;
        import edu.wpi.first.math.geometry.Rotation2d;
        public final class DynamicEditAuto {
          public static final Pose2d START = new Pose2d(1.0, 1.0, Rotation2d.kZero);
          public static final AutoSegment SEG =
              Trailblazer.segment("seg-1")
                  .stopAt(3.0, 1.0, 0.0)
                  .build();
        }
        """;

    var paramsV1 = MAPPER.createObjectNode();
    paramsV1.put("sourceContent", sourceV1);
    paramsV1.put("scope", "WHOLE_AUTO");
    paramsV1.put("alliance", "Blue");
    paramsV1.put("robotConfigId", "581");

    WorkerResponse resp1 = worker.executeRequest("req-1", paramsV1, () -> {});
    assertThat(resp1.ok()).isTrue();
    assertThat(resp1.result()).isNotNull();
    assertEquals(3.0, resp1.result().waypoints().get(0).x(), 1e-4);

    String sourceV2 = sourceV1.replace(".stopAt(3.0, 1.0, 0.0)", ".stopAt(4.25, 1.0, 0.0)");
    var paramsV2 = MAPPER.createObjectNode();
    paramsV2.put("sourceContent", sourceV2);
    paramsV2.put("scope", "WHOLE_AUTO");
    paramsV2.put("alliance", "Blue");
    paramsV2.put("robotConfigId", "581");

    long warmStart = System.nanoTime();
    WorkerResponse resp2 = worker.executeRequest("req-2", paramsV2, () -> {});
    double warmMs = (System.nanoTime() - warmStart) / 1_000_000.0;
    assertThat(resp2.ok()).isTrue();
    assertThat(resp2.result()).isNotNull();
    assertEquals(4.25, resp2.result().waypoints().get(0).x(), 1e-4);
    assertThat(warmMs).isLessThan(1000.0);

    String brokenSource = sourceV2.replace(".build();", ".build(");
    var paramsBroken = MAPPER.createObjectNode();
    paramsBroken.put("sourceContent", brokenSource);
    WorkerResponse respBroken = worker.executeRequest("req-3", paramsBroken, () -> {});
    assertThat(respBroken.ok()).isFalse();
    assertThat(respBroken.stale()).isTrue();
    assertEquals("COMPILE_ERROR", respBroken.errorCode());
    assertThat(respBroken.diagnostics()).isNotEmpty();

    worker.setLatestRequestId("req-5");
    assertThatThrownBy(() ->
            worker.executeRequest(
                "req-4",
                paramsV2,
                () -> {
                  throw new CancellationException("Superseded");
                }))
        .isInstanceOf(CancellationException.class);
  }

  @Test
  void warmWorkerVerifiesCompilerAndReportsSimulatedJreFailure(@TempDir Path tempDir) {
    assertThat(WarmPreviewWorker.resolveSystemCompiler()).isNotNull();
    System.setProperty("trailblazer.preview.simulateMissingCompiler", "true");
    try {
      assertThat(WarmPreviewWorker.resolveSystemCompiler()).isNull();
      IllegalStateException ex =
          assertThrows(IllegalStateException.class, () -> new WarmPreviewWorker(tempDir));
      assertThat(ex.getMessage()).contains("Java 21 JDK with javac is required");
    } finally {
      System.clearProperty("trailblazer.preview.simulateMissingCompiler");
    }
  }

  @Test
  void waypointTolerancesAndAllianceFlipAreSerializedDeterministically() {
    var blueReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));
    var redReq =
        new PreviewRequest(
            SampleTwoCycleAuto.class.getName(),
            "SEGMENT",
            "cycle-1",
            0,
            null,
            "Red",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L));

    PreviewResult blue = PreviewRunner.run(SampleTwoCycleAuto.class, blueReq, () -> {});
    PreviewResult red = PreviewRunner.run(SampleTwoCycleAuto.class, redReq, () -> {});

    assertEquals(3, blue.waypoints().size());

    WaypointEntry wp0 = blue.waypoints().get(0);
    assertEquals(0.35, wp0.withinMeters(), 1e-6);
    assertThat(wp0.hasHeadingTarget()).isFalse();
    assertThat(wp0.targetHeadingDegrees()).isNull();
    assertThat(wp0.headingToleranceDegrees()).isNull();

    WaypointEntry wp1 = blue.waypoints().get(1);
    assertEquals(0.30, wp1.withinMeters(), 1e-6);
    assertThat(wp1.hasHeadingTarget()).isTrue();
    assertThat(wp1.targetHeadingDegrees()).isNotNull();
    assertEquals(-115.0, wp1.targetHeadingDegrees(), 1e-4);
    assertThat(wp1.headingToleranceDegrees()).isNotNull();
    assertEquals(25.0, wp1.headingToleranceDegrees(), 1e-4);
    assertEquals("INTAKE_READY", wp1.marker());
    assertThat(wp1.closestPassMeters()).isLessThanOrEqualTo(wp1.withinMeters() + 0.05);

    WaypointEntry redWp1 = red.waypoints().get(1);
    assertEquals(PreviewRunner.FIELD_2026.lengthMeters() - wp1.x(), redWp1.x(), 1e-4);
    assertEquals(PreviewRunner.FIELD_2026.widthMeters() - wp1.y(), redWp1.y(), 1e-4);
    assertThat(redWp1.targetHeadingDegrees()).isNotNull();
    assertEquals(65.0, redWp1.targetHeadingDegrees(), 1e-4);
    assertThat(blue.keepouts().hardPolygons()).isNotEmpty();
    assertThat(blue.keepouts().marginPolygons()).isNotEmpty();
  }
}
