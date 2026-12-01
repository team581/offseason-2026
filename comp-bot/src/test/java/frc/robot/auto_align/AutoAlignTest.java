package frc.robot.auto_align;

import static org.assertj.core.api.Assertions.assertThat;

import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.autos.TestRobot;
import frc.robot.autos.TrailblazerDriver;
import frc.robot.config.CompAutoField;
import java.util.ArrayDeque;
import java.util.Queue;
import org.junit.jupiter.api.AfterEach;
import org.junit.jupiter.api.BeforeEach;
import org.junit.jupiter.api.Test;

final class AutoAlignTest {
  private static final double DT = 0.02;

  private final Queue<Runnable> pathTasks = new ArrayDeque<>();
  private boolean requested;
  private boolean ready;
  private final double[] time = {100.0};
  private TrailblazerDriver driver;
  private AutoAlign align;

  private void placeRobot(Pose2d pose) {
    driver.robot().localization.resetPose(pose);
  }

  /** One robot loop: background preparation, the manager, then simple kinematics. */
  private void step() {
    while (!pathTasks.isEmpty()) {
      pathTasks.poll().run();
    }
    align.beforePeriodic();
    align.periodic();
    var robot = driver.robot();
    var pose = robot.localization.getPose();
    var command = driver.trailblazer().lastResult().commandedFieldSpeeds();
    if (align.getState() != AutoAlignState.IDLE) {
      robot.localization.resetPose(
          new Pose2d(
              pose.getX() + command.vxMetersPerSecond * DT,
              pose.getY() + command.vyMetersPerSecond * DT,
              pose.getRotation().plus(Rotation2d.fromRadians(command.omegaRadiansPerSecond * DT))));
    }
    time[0] += DT;
  }

  private void stepUntil(AutoAlignState state, int maxLoops) {
    for (int i = 0; i < maxLoops && align.getState() != state; i++) {
      step();
    }
    assertThat(align.getState()).isEqualTo(state);
  }

  @Test
  void closestTargetIsSelectedForBothAlliances() {
    for (var alliance : Alliance.values()) {
      for (var target : AutoAlignTarget.values()) {
        var near = CompAutoField.offset(target.finalPose(alliance), 0.2, 0.1);
        assertThat(AutoAlignTarget.closest(near, alliance)).isEqualTo(target);
      }
    }
    var red = AutoAlignTarget.RIGHT_CLIMB_TOWER.finalPose(Alliance.Red);
    var blue = AutoAlignTarget.RIGHT_CLIMB_TOWER.finalPose(Alliance.Blue);
    assertThat(red).isEqualTo(CompAutoField.FIELD.flipPose(blue));
  }

  @BeforeEach
  void setUp() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(AllianceStationID.Blue1);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
    driver = TestRobot.driver(TestRobot.trailblazer(() -> time[0]), pathTasks::add);
    align = new AutoAlign(driver, () -> requested, () -> ready);
  }

  @Test
  void skipsWaitingWhenMechanismIsAlreadyReady() {
    var target = AutoAlignTarget.RIGHT_TRENCH;
    placeRobot(CompAutoField.offset(target.waitPose(Alliance.Blue), -1.6, 0.0));
    requested = true;
    ready = true;

    for (int i = 0; i < 10 && align.getState() != AutoAlignState.ALIGNING; i++) {
      step();
      assertThat(align.getState()).isNotEqualTo(AutoAlignState.WAITING);
    }
    assertThat(align.getState()).isEqualTo(AutoAlignState.ALIGNING);
  }

  @Test
  void targetStaysLockedWhileHeldAndReselectsOnNextPress() {
    placeRobot(AutoAlignTarget.RIGHT_TRENCH.waitPose(Alliance.Blue));
    requested = true;
    step();
    assertThat(align.getState()).isEqualTo(AutoAlignState.PLANNING);
    assertThat(align.getTarget()).isEqualTo(AutoAlignTarget.RIGHT_TRENCH);

    // Teleport next to the hub while still held: target does not change.
    placeRobot(CompAutoField.offset(AutoAlignTarget.HUB_FRONT.finalPose(Alliance.Blue), -0.2, 0));
    step();
    assertThat(align.getTarget()).isEqualTo(AutoAlignTarget.RIGHT_TRENCH);

    requested = false;
    step();
    assertThat(align.getState()).isEqualTo(AutoAlignState.IDLE);
    assertThat(driver.trailblazer().lastResult().commandedFieldSpeeds().vxMetersPerSecond).isZero();

    requested = true;
    step();
    assertThat(align.getTarget()).isEqualTo(AutoAlignTarget.HUB_FRONT);
  }

  @AfterEach
  void tearDown() {
    requested = false;
    step();
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  @Test
  void waitsAtBeforePoseUntilMechanismReadyThenAligns() {
    var target = AutoAlignTarget.RIGHT_TRENCH;
    placeRobot(CompAutoField.offset(target.waitPose(Alliance.Blue), -1.6, 0.0));
    requested = true;
    ready = false;

    stepUntil(AutoAlignState.WAITING, 10);
    assertThat(align.getTarget()).isEqualTo(target);

    // Hold at the before pose while the mechanism is not ready.
    for (int i = 0; i < 150; i++) {
      step();
    }
    assertThat(align.getState()).isEqualTo(AutoAlignState.WAITING);
    assertThat(driver.trailblazer().atGoal()).isTrue();
    var held = driver.robot().localization.getPose();
    assertThat(held.getTranslation().getDistance(target.waitPose(Alliance.Blue).getTranslation()))
        .isLessThan(0.1);

    ready = true;
    stepUntil(AutoAlignState.ALIGNING, 5);
    stepUntil(AutoAlignState.ALIGNED, 500);
    var aligned = driver.robot().localization.getPose();
    assertThat(
            aligned.getTranslation().getDistance(target.finalPose(Alliance.Blue).getTranslation()))
        .isLessThan(0.1);
  }
}
