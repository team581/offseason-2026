package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.field.FieldClearance;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.StringArraySubscriber;
import edu.wpi.first.networktables.StringPublisher;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import frc.robot.config.CompAutoField;
import java.util.ArrayDeque;
import java.util.Queue;
import org.junit.jupiter.api.Test;

final class AutosFaultsTest {
  @Test
  void logsAndClearsWarmupAndPathCalculationFaults() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var robotManager = TestRobot.robotManager();
    var nt = NetworkTableInstance.getDefault();
    StringArraySubscriber warnings =
        nt.getStringArrayTopic("/SmartDashboard/Alerts/warnings").subscribe(new String[0]);
    StringPublisher autoSelected =
        nt.getStringTopic("/SmartDashboard/Autos/SelectedAuto/selected").publish();

    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    Queue<Runnable> queuedPathTasks = new ArrayDeque<>();
    var autos = new Autos(robotManager, TestRobot.trailblazer(() -> 0, queuedPathTasks::add));

    SmartDashboard.updateValues();
    autoSelected.set(AutoSelection.RIGHT_TRENCH_STRAIGHT_LINE.toString());
    nt.flush();
    SmartDashboard.updateValues();
    autos.periodic();
    SmartDashboard.updateValues();

    assertThat(warnings.get())
        .containsExactlyInAnyOrder(
            "Trailblazer warmup still running", "Trailblazer path calculation still running");

    // Warmup is queued first on the path thread.
    queuedPathTasks.poll().run();
    autos.periodic();
    SmartDashboard.updateValues();

    assertThat(warnings.get())
        .containsExactly("Trailblazer path calculation still running")
        .doesNotContain("Trailblazer warmup still running");

    while (!queuedPathTasks.isEmpty()) {
      queuedPathTasks.poll().run();
    }
    autos.periodic();
    SmartDashboard.updateValues();

    assertThat(warnings.get())
        .doesNotContain(
            "Trailblazer warmup still running", "Trailblazer path calculation still running");
  }

  @Test
  void raisesAFaultForEachPlannedPathThatHitsAnObstacleAndClearsItWhenTheAutoChanges() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var robotManager = TestRobot.robotManager();
    var nt = NetworkTableInstance.getDefault();
    StringArraySubscriber warnings =
        nt.getStringArrayTopic("/SmartDashboard/Alerts/warnings").subscribe(new String[0]);
    StringPublisher autoSelected =
        nt.getStringTopic("/SmartDashboard/Autos/SelectedAuto/selected").publish();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    // A box across the straight line out of the right trench.
    var box =
        ImmutableList.of(
            new Translation2d(2.9, 0.3),
            new Translation2d(3.1, 0.3),
            new Translation2d(3.1, 1.0),
            new Translation2d(2.9, 1.0));
    var field =
        new FieldClearance(
            CompAutoField.FIELD,
            CompAutoField.CLEARANCE.halfLength(),
            CompAutoField.CLEARANCE.halfWidth(),
            CompAutoField.CLEARANCE.margin(),
            ImmutableList.of(box),
            ImmutableList.of("test-box"));
    var autos =
        new Autos(
            robotManager,
            new Trailblazer(TrailblazerConfig.COMP_BOT, field, () -> 0, Runnable::run));

    autoSelected.set(AutoSelection.RIGHT_TRENCH_STRAIGHT_LINE.toString());
    nt.flush();
    SmartDashboard.updateValues();
    autos.periodic();
    autos.periodic();
    SmartDashboard.updateValues();
    assertThat(warnings.get())
        .anyMatch(warning -> warning.startsWith("Path leave-right-trench hits test box at (3.5"));

    autoSelected.set(AutoSelection.DO_NOTHING.toString());
    nt.flush();
    SmartDashboard.updateValues();
    autos.periodic();
    autos.periodic();
    SmartDashboard.updateValues();
    assertThat(warnings.get()).noneMatch(warning -> warning.startsWith("Path "));
  }

  @Test
  void realWarmupCompletesAndClearsWarmupFault() throws Exception {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var robotManager = TestRobot.robotManager();
    var nt = NetworkTableInstance.getDefault();
    StringArraySubscriber warnings =
        nt.getStringArrayTopic("/SmartDashboard/Alerts/warnings").subscribe(new String[0]);

    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    var autos =
        new Autos(
            robotManager,
            new Trailblazer(TrailblazerConfig.COMP_BOT, CompAutoField.CLEARANCE, () -> 0));
    long deadlineNanos = System.nanoTime() + 10_000_000_000L;
    while (System.nanoTime() < deadlineNanos) {
      autos.periodic();
      SmartDashboard.updateValues();
      boolean warmupRunning = false;
      for (String warning : warnings.get()) {
        if (warning.equals("Trailblazer warmup still running")) {
          warmupRunning = true;
          break;
        }
      }
      if (!warmupRunning) {
        break;
      }
      Thread.sleep(10);
    }

    assertThat(warnings.get()).doesNotContain("Trailblazer warmup still running");
  }

  @Test
  void seedsTrailblazerTelemetryKeysBeforeEnable() throws Exception {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var robotManager = TestRobot.robotManager();
    var nt = NetworkTableInstance.getDefault();
    var statusSub = nt.getStringTopic("/Robot/Trailblazer3/Status").subscribe("UNSET");
    var speedSub = nt.getDoubleTopic("/Robot/Trailblazer3/CommandedSpeed").subscribe(-1.0);
    var diagSub = nt.getStringTopic("/Robot/Trailblazer3/Diagnostic").subscribe("UNSET");

    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(true);
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();

    new Autos(robotManager, TestRobot.trailblazer(() -> 0));

    long deadlineNanos = System.nanoTime() + 2_000_000_000L;
    while (System.nanoTime() < deadlineNanos) {
      nt.flush();
      if ("IDLE".equals(statusSub.get()) && speedSub.get() == 0.0 && "".equals(diagSub.get())) {
        break;
      }
      Thread.sleep(10);
    }

    assertThat(statusSub.get()).isEqualTo("IDLE");
    assertThat(speedSub.get()).isEqualTo(0.0);
    assertThat(diagSub.get()).isEmpty();
  }
}
