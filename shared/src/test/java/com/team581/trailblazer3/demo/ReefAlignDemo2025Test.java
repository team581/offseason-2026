package com.team581.trailblazer3.demo;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.preview.PreviewRunner;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.AlignInstance;
import com.team581.trailblazer3.preview.PreviewSchema.AlignOptions;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import com.team581.trailblazer3.preview.PreviewSchema.StateSpanEntry;
import org.junit.jupiter.api.Test;

final class ReefAlignDemo2025Test {
  private static PreviewResult preview(String target, String instance) {
    var options = AlignOptions.DEFAULT;
    options =
        new AlignOptions(
            options.startXMeters(),
            options.startYMeters(),
            options.startHeadingDegrees(),
            options.speedMetersPerSec(),
            options.speedAngleDegrees(),
            options.mechanismReadyMs(),
            options.extraComputeMs(),
            options.coldJvm(),
            options.hold(),
            options.loopMs(),
            false,
            instance,
            true);
    var request =
        new PreviewRequest(
            ReefAlignDemo2025.class.getName(),
            "SEGMENT",
            target,
            0,
            null,
            "Blue",
            "9991",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(),
            options);
    return PreviewRunner.run(ReefAlignDemo2025.class, request, () -> {});
  }

  @Test
  void eachReefPlacementAlignsOnThe2025Field() {
    var result = preview("BRANCH", "C");
    assertThat(result.field()).isEqualTo("2025");
    assertThat(result.align()).isNotNull();
    var align = result.align();
    assertThat(align.instance()).isEqualTo("C");
    assertThat(align.instances())
        .extracting(AlignInstance::name)
        .containsExactly("A", "B", "C", "D", "E", "F", "G", "H", "I", "J", "K", "L");
    assertThat(result.stateSpans())
        .extracting(StateSpanEntry::state)
        .containsExactly("PLANNING", "WAITING", "ALIGNING", "ALIGNED");
    assertThat(align.alignedSeconds()).isNotNull();
    assertThat(align.others()).hasSize(11);
    assertThat(align.others()).allMatch(run -> run.alignedSeconds() != null);
    // Six reef hexagons and coral stations, three per alliance.
    assertThat(result.keepouts().hardPolygons()).hasSize(6);

    assertThat(preview("ALGAE", "").align().instances())
        .extracting(AlignInstance::name)
        .containsExactly("AB", "CD", "EF", "GH", "IJ", "KL");
  }
}
