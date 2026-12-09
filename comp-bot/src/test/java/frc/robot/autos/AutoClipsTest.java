package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.params.provider.Arguments.arguments;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.preview.PreviewRunner;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import edu.wpi.first.hal.HAL;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.regex.Pattern;
import java.util.stream.Stream;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.params.ParameterizedTest;
import org.junit.jupiter.params.provider.Arguments;
import org.junit.jupiter.params.provider.MethodSource;

/**
 * Every auto's planned paths clear the field's obstacles, on both alliances, with every robot's
 * bumpers. Trailblazer never steers around obstacles, so a clip here means the auto needs editing:
 * open it in the Trailblazer preview to see where, and to get suggested fixes.
 */
final class AutoClipsTest {
  private static final Path AUTOS = Path.of("src/main/java/frc/robot/autos");
  private static final Pattern TRAILBLAZER_AUTO = Pattern.compile("\\bextends\\s+TrailblazerAuto<");

  static Stream<Arguments> autos() throws IOException {
    var cases = new ArrayList<Arguments>();
    try (var files = Files.list(AUTOS)) {
      for (var file : files.sorted().toList()) {
        var source = Files.readString(file);
        if (!TRAILBLAZER_AUTO.matcher(source).find()) {
          continue;
        }
        var name = file.getFileName().toString().replace(".java", "");
        for (var alliance : ImmutableList.of("Blue", "Red")) {
          for (var robot : ImmutableList.of("581", "9991", "9981")) {
            cases.add(arguments(name, alliance, robot, source));
          }
        }
      }
    }
    return cases.stream();
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @MethodSource("autos")
  @ParameterizedTest(name = "{0} {1} {2}")
  void plannedPathsClearEveryObstacle(String auto, String alliance, String robot, String source)
      throws ClassNotFoundException {
    var autoClass = Class.forName("frc.robot.autos." + auto);
    var request =
        new PreviewRequest(
            autoClass.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            alliance,
            robot,
            581L,
            source,
            0.0,
            new BuildIdentity("test", "test", 0L),
            ImmutableList.of());
    var result = PreviewRunner.run(autoClass, request, () -> {});
    var clips =
        result.clips().stream()
            .filter(clip -> clip.kind().equals("PLANNED"))
            .map(clip ->
                "%s: %s at (%.2f, %.2f), line %s"
                    .formatted(
                        clip.segmentId(),
                        clip.label(),
                        clip.firstContact().x(),
                        clip.firstContact().y(),
                        clip.line()))
            .toList();
    assertThat(clips).as("%s on %s with robot %s", auto, alliance, robot).isEmpty();
  }
}
