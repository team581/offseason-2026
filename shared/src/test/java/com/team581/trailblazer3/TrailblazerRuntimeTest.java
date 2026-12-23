package com.team581.trailblazer3;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.within;

import com.google.common.collect.ImmutableList;
import com.google.common.primitives.ImmutableDoubleArray;
import com.team581.trailblazer3.MotionTiming.Event;
import com.team581.trailblazer3.Trailblazer.Preparation;
import com.team581.trailblazer3.field.Field2026;
import com.team581.trailblazer3.field.FieldClearance;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.Queue;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.BeforeAll;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

/** What Trailblazer does around the follower: getting plans ready, timing them and watching. */
final class TrailblazerRuntimeTest {
  private static final double DT = 0.02;
  private static final Pose2d START = new Pose2d(2, 2, Rotation2d.kZero);
  private static final ChassisSpeeds STILL = new ChassisSpeeds();
  private static final FieldClearance FIELD = Field2026.clearance(0.44);

  private static final AutoSegment DRIVE =
      Trailblazer.segment("drive").point(new Pose2d(2, 3, Rotation2d.fromDegrees(90))).build();

  /** Turns back on itself at a point it has to pass through, which can't be driven. */
  private static final AutoSegment IMPOSSIBLE =
      Trailblazer.segment("impossible").point(3, 2).within(0).point(START).build();

  @BeforeAll
  static void initHal() {
    HAL.initialize(500, 0);
  }

  private final Queue<Runnable> background = new ArrayDeque<>();
  private double time;
  private Pose2d pose = START;
  private ChassisSpeeds speeds = STILL;

  private Trailblazer trailblazer;

  private Preparation prepare(AutoSegment segment) {
    return trailblazer.prepare(segment, Alliance.Blue, pose, speeds);
  }

  private void runBackground() {
    while (!background.isEmpty()) {
      background.remove().run();
    }
  }

  /** One loop of a robot that does exactly what it is told. */
  private ChassisSpeeds step(@Nullable ModuleSnapshot modules) {
    var command = trailblazer.update(pose, speeds).commandedFieldSpeeds();
    trailblazer.log(command, speeds, modules);
    pose =
        new Pose2d(
            pose.getX() + command.vxMetersPerSecond * DT,
            pose.getY() + command.vyMetersPerSecond * DT,
            pose.getRotation().plus(Rotation2d.fromRadians(command.omegaRadiansPerSecond * DT)));
    speeds = command;
    time += DT;
    return command;
  }

  @Test
  void aFailedPlanStaysFailedUntilItIsForgottenAndThenIsTriedAgain() {
    assertThat(prepare(IMPOSSIBLE)).isEqualTo(Preparation.PLANNING);
    runBackground();
    for (int i = 0; i < 20; i++) {
      assertThat(prepare(IMPOSSIBLE)).isEqualTo(Preparation.FAILED);
    }
    assertThat(background).isEmpty();
    assertThat(trailblazer.planFailure(IMPOSSIBLE, Alliance.Blue)).contains("impossible");

    trailblazer.forget(ImmutableList.of(IMPOSSIBLE));
    assertThat(prepare(IMPOSSIBLE)).isEqualTo(Preparation.PLANNING);
    assertThat(background).hasSize(1);
  }

  @Test
  void aSlowPlanIsNotAFailedPlan() {
    for (int i = 0; i < 50; i++) {
      assertThat(prepare(DRIVE)).isEqualTo(Preparation.PLANNING);
      time += DT;
    }
    assertThat(background).hasSize(1);
    runBackground();
    assertThat(prepare(DRIVE)).isEqualTo(Preparation.READY);
    trailblazer.drive(DRIVE, Alliance.Blue);
    assertThat(trailblazer.timing().seconds(Event.PLAN_READY)).isCloseTo(1.0, within(1e-6));
  }

  @Test
  void plansForTheOtherAllianceOrACancelledRequestDoNotStart() {
    prepare(DRIVE);
    trailblazer.forget(ImmutableList.of(DRIVE));
    runBackground();
    assertThat(trailblazer.hasPlan(DRIVE, Alliance.Blue)).isFalse();

    prepare(DRIVE);
    runBackground();
    assertThat(trailblazer.isReady(DRIVE, Alliance.Red, pose)).isFalse();
    assertThat(trailblazer.isReady(DRIVE, Alliance.Blue, pose)).isTrue();
  }

  @BeforeEach
  void setUp() {
    time = 10;
    pose = START;
    speeds = STILL;
    background.clear();
    trailblazer = new Trailblazer(TrailblazerConfig.COMP_BOT, FIELD, () -> time, background::add);
  }

  @Test
  void timesASegmentFromWhenItWasAskedFor() {
    prepare(DRIVE);
    time += 0.1;
    runBackground();
    assertThat(prepare(DRIVE)).isEqualTo(Preparation.READY);
    trailblazer.drive(DRIVE, Alliance.Blue);
    var timing = trailblazer.timing();
    for (int i = 0; i < 200 && !trailblazer.atGoal(); i++) {
      step(null);
    }
    assertThat(trailblazer.atGoal()).isTrue();
    assertThat(timing.segment()).isEqualTo("drive");
    assertThat(timing.seconds(Event.PLAN_READY)).isCloseTo(0.1, within(1e-6));
    assertThat(timing.seconds(Event.FIRST_COMMAND)).isCloseTo(0.1, within(1e-6));
    assertThat(timing.seconds(Event.FIRST_MOVEMENT)).isBetween(0.11, 0.2);
    double settled =
        Math.max(timing.seconds(Event.POSITION_SETTLED), timing.seconds(Event.HEADING_SETTLED));
    assertThat(timing.seconds(Event.FINISH_REACHED)).isBetween(0.5, settled);
    assertThat(timing.seconds(Event.COMPLETED)).isBetween(settled, settled + 0.2);
    assertThat(timing.seconds(Event.HANDOFF)).isNaN();
    double completed = timing.seconds(Event.COMPLETED);
    // Asking for the next segment doesn't disturb this one's times.
    time += 0.5;
    var back = Trailblazer.segment("back").point(START).build();
    prepare(back);
    assertThat(trailblazer.timing()).isSameAs(timing);
    trailblazer.stop();
    assertThat(timing.seconds(Event.HANDOFF)).isGreaterThan(completed + 0.4);
    time += 0.1;
    runBackground();
    assertThat(prepare(back)).isEqualTo(Preparation.READY);
    trailblazer.drive(back, Alliance.Blue);
    assertThat(trailblazer.timing().segment()).isEqualTo("back");
    assertThat(trailblazer.timing().seconds(Event.PLAN_READY)).isCloseTo(0.1, within(1e-6));
  }

  @Test
  void watchingTheWheelsDoesNotChangeAnyCommand() {
    var wheels = ImmutableDoubleArray.of(1.5, 1.5, 1.5, 1.5);
    var still = ImmutableDoubleArray.of(0, 0, 0, 0);
    var runs = new ArrayList<List<ChassisSpeeds>>();
    for (boolean watching : new boolean[] {false, true}) {
      setUp();
      prepare(DRIVE);
      runBackground();
      trailblazer.drive(DRIVE, Alliance.Blue);
      var commands = new ArrayList<ChassisSpeeds>();
      for (int i = 0; i < 100; i++) {
        commands.add(step(watching ? new ModuleSnapshot(time, wheels, still, 0, 0, 0) : null));
      }
      runs.add(commands);
    }
    assertThat(runs.get(1)).containsExactlyElementsOf(runs.get(0));
  }
}
