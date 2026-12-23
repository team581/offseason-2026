package com.team581.trailblazer3.preview;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatThrownBy;

import com.fasterxml.jackson.databind.ObjectMapper;
import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.preview.PreviewRunner.PreviewRequest;
import com.team581.trailblazer3.preview.PreviewSchema.BuildIdentity;
import com.team581.trailblazer3.preview.PreviewSchema.PreviewResult;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.system.plant.DCMotor;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.Test;

final class DriveProfileTest {
  private static final ObjectMapper MAPPER = new ObjectMapper();

  private static DriveProfile profile(String json) throws Exception {
    return DriveProfile.parse(MAPPER.readTree(json));
  }

  private static PreviewResult run(DriveProfile expected, @Nullable DriveProfile simulated) {
    var request =
        new PreviewRequest(
            SwervePlantTest.StrafeAuto.class.getName(),
            "WHOLE_AUTO",
            null,
            0,
            null,
            "Blue",
            "581",
            581L,
            "",
            0.0,
            new BuildIdentity("src", "cp", 1L),
            ImmutableList.of(),
            PreviewSchema.AlignOptions.DEFAULT,
            expected,
            simulated,
            ModuleStart.FORWARD);
    return PreviewRunner.run(SwervePlantTest.StrafeAuto.class, request, () -> {});
  }

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  @Test
  void anEmptyProfileIsTheRobotsOwn() throws Exception {
    assertThat(profile("{}").applyTo(TrailblazerConfig.COMP_BOT))
        .isSameAs(TrailblazerConfig.COMP_BOT);
    assertThat(DriveProfile.parse(null)).isEqualTo(DriveProfile.NONE);
  }

  @Test
  void aSlowerSimulatedDriveMovesDifferentlyWithoutChangingThePlan() throws Exception {
    var lag95 = profile("{\"driveResponseLagSeconds\": 0.095}");
    var matched = run(DriveProfile.NONE, null);
    var mismatched = run(DriveProfile.NONE, lag95);
    var robot = PreviewRunner.robotProfile("581").withProfiles(DriveProfile.NONE, lag95);
    assertThat(robot.config()).isSameAs(TrailblazerConfig.COMP_BOT);
    assertThat(robot.simConfig().carpet().driveResponseLagSeconds()).isEqualTo(0.095);
    // Same plan, different motion.
    assertThat(mismatched.mathPath()).isEqualTo(matched.mathPath());
    assertThat(mismatched.trajectory()).isNotEqualTo(matched.trajectory());

    // Expecting the slow drive changes Trailblazer too, and both sides then match.
    var expectedSlow = run(lag95, null);
    var slow = PreviewRunner.robotProfile("581").withProfiles(lag95, null);
    assertThat(slow.simConfig()).isSameAs(slow.config());
    assertThat(expectedSlow.trajectory()).isNotEqualTo(mismatched.trajectory());
  }

  @Test
  void changesOnlyTheNumbersItNames() throws Exception {
    var config =
        profile("{\"massKg\": 72, \"driveMotor\": \"Falcon500\"}")
            .applyTo(TrailblazerConfig.COMP_BOT);
    assertThat(config.robot().massKg()).isEqualTo(72);
    assertThat(config.robot().driveMotor().freeSpeedRadPerSec)
        .isEqualTo(DCMotor.getFalcon500(1).freeSpeedRadPerSec);
    assertThat(config.robot().steerMotor())
        .isSameAs(TrailblazerConfig.COMP_BOT.robot().steerMotor());
    assertThat(config.carpet()).isEqualTo(TrailblazerConfig.COMP_BOT.carpet());
    assertThat(config.robot().yawMoiKgMetersSq())
        .isEqualTo(TrailblazerConfig.COMP_BOT.robot().yawMoiKgMetersSq());
  }

  @Test
  void defaultRequestIsUnchanged() {
    var plain =
        PreviewRunner.run(
            SwervePlantTest.StrafeAuto.class,
            new PreviewRequest(
                SwervePlantTest.StrafeAuto.class.getName(),
                "WHOLE_AUTO",
                null,
                0,
                null,
                "Blue",
                "581",
                581L,
                "",
                0.0,
                new BuildIdentity("src", "cp", 1L)),
            () -> {});
    var explicit = run(DriveProfile.NONE, null);
    assertThat(explicit.trajectory()).containsExactlyElementsOf(plain.trajectory());
  }

  @Test
  void rejectsTyposAndImpossibleRobots() {
    assertThatThrownBy(() -> profile("{\"mass\": 50}"))
        .isInstanceOf(IllegalArgumentException.class)
        .hasMessageContaining("mass");
    assertThatThrownBy(() -> profile("{\"driveMotor\": \"Kraken\"}"))
        .isInstanceOf(IllegalArgumentException.class);
    assertThatThrownBy(() -> profile("{\"massKg\": \"heavy\"}"))
        .isInstanceOf(IllegalArgumentException.class);
    assertThatThrownBy(() -> profile("{\"massKg\": 200}").applyTo(TrailblazerConfig.COMP_BOT))
        .isInstanceOf(IllegalArgumentException.class);
  }
}
