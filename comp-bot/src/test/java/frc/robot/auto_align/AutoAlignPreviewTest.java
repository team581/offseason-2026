package frc.robot.auto_align;

import static org.assertj.core.api.Assertions.assertThat;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.fasterxml.jackson.databind.node.ObjectNode;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.StateSpanEntry;
import com.team581.trailblazer3.preview.PreviewSchema.WaypointEntry;
import com.team581.trailblazer3.preview.WarmPreviewWorker;
import edu.wpi.first.hal.HAL;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.List;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** Runs AutoAlignTarget through the same warm preview worker the editor preview uses. */
final class AutoAlignPreviewTest {
  private static final ObjectMapper MAPPER = new ObjectMapper();
  private static final Path ROOT = Path.of(System.getProperty("user.dir")).getParent();
  private static final Path SOURCE =
      ROOT.resolve("comp-bot/src/main/java/frc/robot/auto_align/AutoAlignTarget.java");

  private static int lineOf(String source, String text) {
    var lines = source.lines().toList();
    for (int i = 0; i < lines.size(); i++) {
      if (lines.get(i).contains(text)) {
        return i + 1;
      }
    }
    throw new AssertionError("Missing line: " + text);
  }

  private static ObjectNode request(String source, int cursorLine, double mechanismReadyMs) {
    var params = MAPPER.createObjectNode();
    params.put("sourceFile", SOURCE.toString());
    params.put("sourceContent", source);
    params.put("scope", "CURSOR");
    params.put("cursorLine", cursorLine);
    params.put("alliance", "Blue");
    params.put("robotConfigId", "581");
    var align = params.putObject("align");
    align.put("startXMeters", -1.8);
    align.put("startYMeters", 0.7);
    align.put("mechanismReadyMs", mechanismReadyMs);
    align.put("hold", "ZERO");
    align.put("loopMs", 20.0);
    return params;
  }

  private static PreviewResult run(WarmPreviewWorker worker, ObjectNode params) {
    var response = worker.executeRequest("align", params, () -> {});
    assertThat(response.ok()).as("%s %s", response.errorMessage(), response.diagnostics()).isTrue();
    return response.result();
  }

  private static List<String> states(PreviewResult result) {
    return result.stateSpans().stream().map(StateSpanEntry::state).toList();
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void movingPressThatCoastsWhilePlanningStillAligns() throws Exception {
    var source = Files.readString(SOURCE);
    var worker = new WarmPreviewWorker(ROOT);
    var params = request(source, lineOf(source, "HUB_FRONT("), 140);
    var align = (ObjectNode) params.get("align");
    align.put("startXMeters", -1.65);
    align.put("startYMeters", -2.5);
    align.put("speedMetersPerSec", 1.5);
    align.put("speedAngleDegrees", -40.0);
    align.put("hold", "COAST");
    align.put("coldJvm", true);
    align.put("others", false);
    align.put("sweep", false);
    var result = run(worker, params);
    // 3 cm a loop used to drop every plan: each is now planned from where the robot will be.
    // The cold first plan and the one after it are timed wrong, and dropped.
    assertThat(result.align().alignedSeconds()).isNotNull();
    assertThat(result.align().droppedPlans()).isLessThanOrEqualTo(2);
  }

  @Test
  void previewsTheTargetUnderTheCursorWithLiveTolerancesAndSourceLines() {
    String source;
    try {
      source = Files.readString(SOURCE);
    } catch (java.io.IOException e) {
      throw new AssertionError(e);
    }
    var worker = new WarmPreviewWorker(ROOT);
    int pointsLine = lineOf(source, "\"auto-align-right_trench\"");
    int throughLine = pointsLine + 1;
    int waitLine = pointsLine + 3;
    int stopLine = pointsLine + 4;
    assertThat(source.lines().skip(throughLine - 1).findFirst().orElseThrow())
        .contains(".through(-1.25, 0.0)");
    assertThat(source.lines().skip(waitLine - 1).findFirst().orElseThrow()).contains(".waitAt(");

    var waiting = run(worker, request(source, pointsLine, 2000));
    assertThat(waiting.activeSegmentId()).isEqualTo("RIGHT_TRENCH");
    assertThat(waiting.segments())
        .extracting(s -> s.id())
        .containsExactly("HUB_FRONT", "RIGHT_TRENCH", "RIGHT_CLIMB_TOWER");
    assertThat(states(waiting)).containsExactly("PLANNING", "WAITING", "ALIGNING", "ALIGNED");
    assertThat(waiting.align()).isNotNull();
    assertThat(waiting.align().alignedSeconds()).isNotNull();
    assertThat(waiting.align().alignedSeconds()).isGreaterThan(2.0);
    assertThat(waiting.waypoints())
        .extracting(WaypointEntry::sourceLine)
        .containsExactly(throughLine, waitLine, stopLine);
    assertThat(waiting.waypoints().get(0).withinMeters()).isEqualTo(0.25);

    // Mechanism already ready: skip the wait point and drive straight in.
    var direct = run(worker, request(source, pointsLine, 0));
    assertThat(states(direct)).containsExactly("PLANNING", "ALIGNING", "ALIGNED");
    assertThat(direct.waypoints()).hasSize(2);

    // An unsaved edit to the blend radius shows up in the next preview.
    var edited =
        source.replace(
            ".through(-1.25, 0.0)\n          .within(0.25)",
            ".through(-1.25, 0.0)\n          .within(0.6)");
    assertThat(edited).isNotEqualTo(source);
    var live = run(worker, request(edited, pointsLine, 0));
    assertThat(live.waypoints().get(0).withinMeters()).isEqualTo(0.6);
  }

  @Test
  void sweepTimesStartCellsAroundTheTarget() throws Exception {
    var source = Files.readString(SOURCE);
    var worker = new WarmPreviewWorker(ROOT);
    var params = request(source, lineOf(source, "HUB_FRONT("), 450);
    ((ObjectNode) params.get("align")).put("sweep", true);
    var result = run(worker, params);
    assertThat(result.align().sweep()).isNotEmpty();
    assertThat(result.align().sweep()).anyMatch(cell -> cell.alignedSeconds() != null);
  }
}
