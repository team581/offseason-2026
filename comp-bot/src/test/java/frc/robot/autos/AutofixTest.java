package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.team581.trailblazer3.preview.Autofix;
import com.team581.trailblazer3.preview.WarmPreviewWorker;
import edu.wpi.first.hal.HAL;
import java.nio.file.Files;
import java.nio.file.Path;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

/** The preview's autofix, run the way the extension runs it, on a turn that clips the tower. */
final class AutofixTest {
  private static final ObjectMapper MAPPER = new ObjectMapper();

  private static final String FIXTURE =
      """
      package frc.robot.autos;

      import com.team581.trailblazer3.AutoSegment;
      import com.team581.trailblazer3.Trailblazer;
      import edu.wpi.first.math.geometry.Pose2d;
      import edu.wpi.first.math.geometry.Rotation2d;
      import frc.robot.config.CompAutoField;
      import frc.robot.robot_manager.RobotManager;

      final class AutofixFixtureAuto extends TrailblazerAuto<AutofixFixtureAuto.State> {
        enum State {
          DRIVE,
          DONE
        }

        private static final Pose2d START = %s;

        private static final Pose2d END = %s;

        static final AutoSegment SEGMENT =
            Trailblazer.segment("fixture").stopAt(END)%s.build();

        AutofixFixtureAuto(RobotManager robot, Trailblazer trailblazer) {
          super(State.DRIVE, START, robot, trailblazer, SEGMENT);
        }

        @Override
        protected void afterTransition(State newState) {
          switch (newState) {
            case DRIVE -> drive(SEGMENT);
            case DONE -> stopDriving();
          }
        }

        @Override
        protected State getNextState(State currentState) {
          return currentState == State.DRIVE && atGoal() ? State.DONE : currentState;
        }
      }
      """;

  /**
   * Previews {@code source}, asks for fixes to its first planned clip, and checks that each one is
   * applicable, removes every planned clip, and undoes to the same text. Returns the fix kinds.
   */
  private static java.util.List<String> checkFixes(String source, String cause, String label)
      throws Exception {
    var file = root().resolve("comp-bot/src/main/java/frc/robot/autos/AutofixFixtureAuto.java");
    var worker = new WarmPreviewWorker(root());
    var params = MAPPER.createObjectNode();
    params.put("sourceFile", file.toString());
    params.put("sourceContent", source);
    params.put("scope", "WHOLE_AUTO");
    params.put("alliance", "Blue");
    params.put("robotConfigId", "581");

    var preview = worker.executeRequest("preview", params, () -> {});
    assertThat(preview.ok()).withFailMessage("%s", preview.errorMessage()).isTrue();
    var clip =
        preview.result().clips().stream()
            .filter(c -> c.kind().equals("PLANNED"))
            .findFirst()
            .orElseThrow();
    assertEquals(cause, clip.cause());
    assertEquals(label, clip.label());

    var request = params.deepCopy();
    request.set("clip", MAPPER.valueToTree(clip));
    var fixes = worker.executeAutofix("fix", request, () -> {});
    assertThat(fixes.ok()).withFailMessage("%s", fixes.errorMessage()).isTrue();
    assertThat(fixes.candidates()).isNotEmpty();

    for (var candidate : fixes.candidates()) {
      assertThat(candidate.applicable()).withFailMessage("%s", candidate.reason()).isTrue();
      var edited = Autofix.apply(source, candidate.edit());
      assertThat(edited).contains(candidate.code());
      var check = params.deepCopy();
      check.put("sourceContent", edited);
      var after = worker.executeRequest("check", check, () -> {});
      assertThat(after.result().clips())
          .as(candidate.title())
          .noneMatch(c -> c.kind().equals("PLANNED"));
      // The edit only adds or swaps the text it names, so undoing it gives the file back.
      var edit = candidate.edit();
      var replaced =
          new Autofix.Edit(
              edit.line(),
              edit.column(),
              edit.line() + (int) edit.text().chars().filter(ch -> ch == '\n').count(),
              edit.text().contains("\n")
                  ? edit.text().length() - edit.text().lastIndexOf('\n') - 1
                  : edit.column() + edit.text().length(),
              source.substring(
                  offset(source, edit.line(), edit.column()),
                  offset(source, edit.endLine(), edit.endColumn())));
      assertEquals(source, Autofix.apply(edited, replaced), candidate.title());
    }
    return fixes.candidates().stream().map(Autofix.Candidate::kind).toList();
  }

  private static int offset(String text, int line, int column) {
    int at = 0;
    for (int l = 1; l < line; l++) {
      at = text.indexOf('\n', at) + 1;
    }
    return at + column;
  }

  private static Path root() {
    var cwd = Path.of(System.getProperty("user.dir")).toAbsolutePath().normalize();
    return Files.isRegularFile(cwd.resolve("settings.gradle")) ? cwd : cwd.getParent();
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  /** A strafe along the alliance wall whose bumpers run 23 cm into the tower the whole way past. */
  @Test
  void pathClipFixesGoAroundTheObstacle() throws Exception {
    var kinds =
        checkFixes(
            FIXTURE.formatted(
                "new Pose2d(1.3, 1.5, Rotation2d.kZero)",
                "new Pose2d(1.3, 6.0, Rotation2d.kZero)",
                ""),
            "PATH",
            "Path clips blue climb tower");
    assertThat(kinds).containsOnly("POINT_OFF_OBSTACLE");
  }

  /** A strafe out of the right trench with a 180° turn that sweeps a corner into the tower. */
  @Test
  void turnClipFixesFinishTheTurnSoonerOrAtANewPoint() throws Exception {
    var kinds =
        checkFixes(
            FIXTURE.formatted(
                "CompAutoField.RIGHT_TRENCH_EXIT",
                "new Pose2d(START.getX(), START.getY() + 4.0,"
                    + " START.getRotation().plus(Rotation2d.k180deg))",
                ".counterClockwise()"),
            "TURN",
            "Turn clips blue climb tower");
    assertThat(kinds).isSubsetOf("FINISH_TURN_EARLIER", "FINISH_TURN_AT_POINT", "TURN_OTHER_WAY");
  }
}
