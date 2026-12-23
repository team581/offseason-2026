package frc.robot;

import static java.util.Comparator.comparingLong;
import static org.assertj.core.api.Assertions.assertThat;

import com.google.common.collect.ImmutableList;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.networktables.PubSubOption;
import edu.wpi.first.util.datalog.DataLogReader;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import edu.wpi.first.wpilibj.simulation.XboxControllerSim;
import edu.wpi.first.wpilibj.smartdashboard.SmartDashboard;
import java.io.IOException;
import java.nio.file.Files;
import java.nio.file.Path;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.LinkedHashSet;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.TreeMap;
import java.util.function.BooleanSupplier;
import org.junit.jupiter.api.Test;
import org.junit.jupiter.api.condition.EnabledIfEnvironmentVariable;

/**
 * Headless full-robot simulation for manual verification. Runs the real {@link Robot} loop at real
 * time with simulated DS and controllers, then summarizes the produced wpilog.
 *
 * <p>Only runs when {@code SIM_SCENARIO} is set: {@code auto:<chooser name>} or {@code align}.
 * {@code SIM_OUT} names the summary file.
 */
@EnabledIfEnvironmentVariable(named = "SIM_SCENARIO", matches = ".+")
final class SimHarnessTest {
  private static final class HarnessRobot extends Robot {
    void tick() {
      loopFunc();
    }
  }

  private static final double PERIOD = 0.02;

  private static Object call(Object target, String method) {
    try {
      var m = target.getClass().getMethod(method);
      return m.invoke(target);
    } catch (ReflectiveOperationException e) {
      throw new LinkageError(e.getMessage(), e);
    }
  }

  private static void ds(boolean enabled, boolean autonomous) {
    DriverStationSim.setAutonomous(autonomous);
    DriverStationSim.setEnabled(enabled);
    DriverStationSim.notifyNewData();
  }

  private static Object field(Object target, String name) {
    try {
      var f = Robot.class.getDeclaredField(name);
      f.setAccessible(true);
      return f.get(target);
    } catch (ReflectiveOperationException e) {
      throw new LinkageError(e.getMessage(), e);
    }
  }

  private static Object robotManagerField(Object robotManager, String name) {
    try {
      return robotManager.getClass().getField(name).get(robotManager);
    } catch (ReflectiveOperationException e) {
      throw new LinkageError(e.getMessage(), e);
    }
  }

  private final StringBuilder out = new StringBuilder();

  private HarnessRobot robot;

  private long nextLoopNanos;

  private final Map<String, double[]> windows = new HashMap<>();

  private final List<String> failures = new ArrayList<>();

  private void line(String format, Object... args) {
    var s = String.format(Locale.ROOT, format, args);
    out.append(s).append('\n');
    System.out.println("SIM " + s);
  }

  private void loop() {
    long now = System.nanoTime();
    if (nextLoopNanos > now) {
      try {
        Thread.sleep(
            (nextLoopNanos - now) / 1_000_000L, (int) ((nextLoopNanos - now) % 1_000_000L));
      } catch (InterruptedException e) {
        Thread.currentThread().interrupt();
      }
    }
    nextLoopNanos = Math.max(nextLoopNanos, now) + (long) (PERIOD * 1e9);
    robot.tick();
    SmartDashboard.updateValues();
  }

  private void markWindow(String name, long startUs, long endUs) {
    windows.put(name, new double[] {startUs, endUs});
  }

  private void runAlign() throws Exception {
    var robotManager = (frc.robot.robot_manager.RobotManager) field(robot, "robotManager");
    var align = (frc.robot.auto_align.AutoAlign) field(robot, "autoAlign");
    var hood = (frc.robot.shooter_hood.ShooterHood) field(robot, "shooterHood");
    var operator = new XboxControllerSim(1);
    var driver = new XboxControllerSim(0);
    driver.notifyNewData();

    ds(false, false);
    runFor(1.0);
    ds(true, false);
    runFor(0.5);
    operator.setBackButton(true);
    operator.notifyNewData();
    runFor(0.1);
    operator.setBackButton(false);
    operator.notifyNewData();
    runFor(1.0);
    line("hoodState=%s hoodAngle=%.2f", hood.getState(), hood.getAngle());

    var starts =
        ImmutableList.of(
            new Pose2d(3.2, 1.0, Rotation2d.k180deg),
            new Pose2d(2.6, 5.5, Rotation2d.kZero),
            new Pose2d(1.0, 2.0, Rotation2d.kZero));
    if ("red".equals(System.getenv("SIM_ALLIANCE"))) {
      var flipped = new ArrayList<Pose2d>();
      for (var start : starts) {
        flipped.add(frc.robot.config.CompAutoField.FIELD.flipPose(start));
      }
      starts = ImmutableList.copyOf(flipped);
    }

    int run = 0;
    for (var start : starts) {
      run++;
      robotManager.localization.resetPose(start);
      runFor(0.5);
      long pressUs = RobotController.getFPGATime();
      operator.setAButton(true);
      operator.notifyNewData();

      var states = new ArrayList<String>();
      String lastState = "";
      double t = 0;
      double hoodMoveStart = -1;
      double hoodReadyAt = -1;
      double hoodAngleAtReady = Double.NaN;
      boolean readyBeforeArrival = false;
      double waitingStartAt = -1;
      Pose2d waitingPose = null;
      double alignedAt = -1;
      double startAngle = hood.getAngle();
      boolean leftWaitingBeforeReady = false;
      BooleanSupplier ready = robotManager::isHoodAlignDemoReady;
      while (t < 15.0) {
        loop();
        t += PERIOD;
        String state = align.getState().name();
        boolean isReady = ready.getAsBoolean();
        if (!state.equals(lastState)) {
          states.add(String.format(Locale.ROOT, "%s@%.2f", state, t));
          if (state.equals("WAITING")) {
            waitingStartAt = t;
          }
          if (lastState.equals("WAITING") && hoodReadyAt < 0) {
            leftWaitingBeforeReady = true;
          }
          lastState = state;
        }
        if (hoodMoveStart < 0 && !MathUtil.isNear(hood.getAngle(), startAngle, 0.5)) {
          hoodMoveStart = t;
        }
        if (isReady && hoodReadyAt < 0) {
          hoodReadyAt = t;
          hoodAngleAtReady = hood.getAngle();
          if (!MathUtil.isNear(
              hood.getAngle(),
              frc.robot.shooter_hood.ShooterHoodConfig.ALIGN_DEMO_ANGLE,
              frc.robot.shooter_hood.ShooterHoodConfig.TOLERANCE)) {
            readyBeforeArrival = true;
          }
          if (state.equals("WAITING")) {
            waitingPose = robotManager.localization.getPose();
          }
        }
        if (state.equals("ALIGNED") && alignedAt < 0) {
          alignedAt = t;
        }
        if (alignedAt >= 0 && t > alignedAt + 0.5) {
          break;
        }
      }
      var target = align.getTarget();
      var alliance = edu.wpi.first.wpilibj.DriverStation.getAlliance().orElseThrow();
      var finalPose = target.finalPose(alliance);
      var beforePose = target.waitPose(alliance);
      var endPose = robotManager.localization.getPose();
      line("run%d start=%s target=%s states=%s", run, start, target, states);
      line(
          "run%d hood start=%.1f moveStart=%.2fs readyAt=%.2fs angleAtReady=%.2f"
              + " readyBeforeArrival=%s leftWaitingBeforeReady=%s",
          run,
          startAngle,
          hoodMoveStart,
          hoodReadyAt,
          hoodAngleAtReady,
          readyBeforeArrival,
          leftWaitingBeforeReady);
      if (waitingPose != null) {
        line(
            "run%d waitingStart=%.2fs poseWhenReady=%s distToBefore=%.3fm",
            run,
            waitingStartAt,
            waitingPose,
            waitingPose.getTranslation().getDistance(beforePose.getTranslation()));
      }
      line(
          "run%d alignedAt=%.2fs endPose=%s distToFinal=%.3fm headingErr=%.1fdeg",
          run,
          alignedAt,
          endPose,
          endPose.getTranslation().getDistance(finalPose.getTranslation()),
          endPose.getRotation().minus(finalPose.getRotation()).getDegrees());

      // Release: driver control must resume on the next loop.
      long releaseUs = RobotController.getFPGATime();
      operator.setAButton(false);
      operator.notifyNewData();
      loop();
      line(
          "run%d afterRelease1Loop robot=%s swerve=%s align=%s",
          run, robotManager.getState(), robotManager.swerve.getState(), align.getState());
      runFor(1.0);
      markWindow("align" + run, pressUs, releaseUs);
    }
  }

  /**
   * Selects {@code autoName} while disabled, checks the robot reports it and its start pose, then
   * runs autonomous until Trailblazer reaches {@code AT_GOAL} and the auto reaches {@code
   * SIM_EXPECT_STEP} (default {@code DONE}), or {@code SIM_AUTO_SECONDS} (default 15) pass. Setting
   * {@code SIM_EXPECT_STEP} only waits for that step, for autos that end by shooting. Records a
   * failure for the wrong auto, the wrong start pose, a timeout, or a keepout violation.
   */
  private void runAuto(String autoName) {
    var nt = NetworkTableInstance.getDefault();
    // DogLog publishes under /Robot/ from its own thread, so read every value it queued.
    var queued =
        new PubSubOption[] {PubSubOption.pollStorage(1000), PubSubOption.keepDuplicates(true)};
    var selected = nt.getStringTopic("/Robot/Autos/SelectedAutoName").subscribe("");
    var atStart = nt.getBooleanTopic("/Robot/Autos/AtExpectedStartPose").subscribe(false);
    var steps = nt.getStringTopic("/Robot/Autos/Step").subscribe("", queued);
    var statuses = nt.getStringTopic("/Robot/Trailblazer3/Status").subscribe("", queued);
    var keepout =
        nt.getBooleanTopic("/Robot/Trailblazer3/KeepoutViolation").subscribe(false, queued);
    var chooser = nt.getStringTopic("/SmartDashboard/Autos/SelectedAuto/selected").publish();
    ds(false, true);
    for (int i = 0; i < 150; i++) {
      chooser.set(autoName);
      nt.flush();
      loop();
    }
    var robotManager = field(robot, "robotManager");
    var localization = robotManagerField(robotManager, "localization");
    line(
        "auto=%s selected=%s startPose=%s atExpectedStartPose=%s",
        autoName, selected.get(), call(localization, "getPose"), atStart.get());
    if (!autoName.equals(selected.get())) {
      failures.add("Wrong auto: robot selected " + selected.get());
      return;
    }
    if (!atStart.get()) {
      failures.add("Robot is not at the auto's start pose");
      return;
    }

    String expectedStep = System.getenv("SIM_EXPECT_STEP");
    String doneStep = expectedStep == null ? "DONE" : expectedStep;
    double timeout = Double.parseDouble(System.getenv().getOrDefault("SIM_AUTO_SECONDS", "15"));
    steps.readQueue();
    statuses.readQueue();
    keepout.readQueue();
    var seenSteps = new LinkedHashSet<String>();
    // An auto that ends some other way, like shooting, isn't driving when it finishes.
    boolean atGoal = false;
    boolean needsGoal = expectedStep == null;
    boolean violated = false;
    double t = 0;
    long enableUs = RobotController.getFPGATime();
    ds(true, true);
    try {
      while (t < timeout
          && !violated
          && !((atGoal || !needsGoal) && seenSteps.contains(doneStep))) {
        loop();
        t += PERIOD;
        for (var step : steps.readQueue()) {
          seenSteps.add(step.value);
        }
        for (var status : statuses.readQueue()) {
          atGoal |= "AT_GOAL".equals(status.value);
        }
        for (var violation : keepout.readQueue()) {
          violated |= violation.value;
        }
      }
    } finally {
      ds(false, true);
    }
    markWindow("auto", enableUs, RobotController.getFPGATime());
    line(
        "endPose=%s steps=%s atGoal=%s keepoutViolation=%s after=%.2fs",
        call(localization, "getPose"), seenSteps, atGoal, violated, t);
    if (violated) {
      failures.add("Keepout violation");
    } else if ((needsGoal && !atGoal) || !seenSteps.contains(doneStep)) {
      failures.add(
          String.format(
              Locale.ROOT,
              "No %s%s within %.0fs; steps %s",
              needsGoal ? "AT_GOAL and " : "",
              doneStep,
              timeout,
              seenSteps));
    }
  }

  private int runFor(double seconds) {
    int loops = (int) Math.round(seconds / PERIOD);
    for (int i = 0; i < loops; i++) {
      loop();
    }
    return loops;
  }

  private void summarizeLog(long startMillis) throws IOException {
    Path logDir = Path.of("logs");
    Path newest;
    try (var files = Files.list(logDir)) {
      newest =
          files
              .filter(p -> p.toString().endsWith(".wpilog"))
              .filter(p -> p.toFile().lastModified() >= startMillis - 5000)
              .max(comparingLong(p -> p.toFile().lastModified()))
              .orElseThrow();
    }
    line("log=%s", newest.toAbsolutePath());
    var reader = new DataLogReader(newest.toString());
    Map<Integer, String> names = new HashMap<>();
    Map<Integer, String> types = new HashMap<>();
    Map<String, List<double[]>> doubles = new TreeMap<>();
    Map<String, List<String>> strings = new TreeMap<>();
    Map<String, Integer> counts = new TreeMap<>();
    for (var record : reader) {
      if (record.isStart()) {
        var data = record.getStartData();
        names.put(data.entry, data.name);
        types.put(data.entry, data.type);
        continue;
      }
      if (record.isControl()) {
        continue;
      }
      var name = names.get(record.getEntry());
      if (name == null) {
        continue;
      }
      counts.merge(name, 1, Integer::sum);
      var type = types.get(record.getEntry());
      if ("double".equals(type)) {
        doubles
            .computeIfAbsent(name, k -> new ArrayList<>())
            .add(new double[] {record.getTimestamp(), record.getDouble()});
      } else if ("int64".equals(type)) {
        doubles
            .computeIfAbsent(name, k -> new ArrayList<>())
            .add(new double[] {record.getTimestamp(), record.getInteger()});
      } else if ("string".equals(type)) {
        strings
            .computeIfAbsent(name, k -> new ArrayList<>())
            .add(
                String.format(
                    Locale.ROOT, "%.2f:%s", record.getTimestamp() / 1e6, record.getString()));
      }
    }

    for (var window : windows.entrySet()) {
      double startUs = window.getValue()[0];
      double endUs = window.getValue()[1];
      line("== window %s (%.2fs)", window.getKey(), (endUs - startUs) / 1e6);
      for (var entry : doubles.entrySet()) {
        var key = entry.getKey();
        if (!(key.contains("Scheduler/Autos/")
            || key.contains("Scheduler/AutoAlign/")
            || key.contains("Trailblazer3/CommandedSpeed")
            || key.contains("Trailblazer3/MeasuredSpeed")
            || key.contains("AutoAlign/")
            || key.contains("Scheduler/RobotPeriodicExecution"))) {
          continue;
        }
        var values = new ArrayList<Double>();
        for (var sample : entry.getValue()) {
          if (sample[0] >= startUs && sample[0] <= endUs) {
            values.add(sample[1]);
          }
        }
        if (values.isEmpty()) {
          continue;
        }
        if (key.contains("Scheduler/")) {
          values.replaceAll(v -> v * 1e6); // seconds -> microseconds
        }
        values.sort(Double::compare);
        double sum = 0;
        for (double v : values) {
          sum += v;
        }
        line(
            "  %s n=%d mean=%.1f p50=%.1f p95=%.1f max=%.1f",
            key,
            values.size(),
            sum / values.size(),
            values.get(values.size() / 2),
            values.get((int) Math.min(values.size() - 1, Math.floor(values.size() * 0.95))),
            values.get(values.size() - 1));
      }
      for (var entry : strings.entrySet()) {
        var key = entry.getKey();
        if (!(key.contains("AutoAlign/")
            || key.contains("Trailblazer3/Status")
            || key.contains("Trailblazer3/Diagnostic")
            || key.contains("Autos/Step"))) {
          continue;
        }
        var inWindow = new ArrayList<String>();
        for (var s : entry.getValue()) {
          double ts = Double.parseDouble(s.substring(0, s.indexOf(':'))) * 1e6;
          if (ts >= startUs - 1e5 && ts <= endUs + 1e5) {
            inWindow.add(
                String.format(
                    Locale.ROOT, "%.2f%s", ts / 1e6 - startUs / 1e6, s.substring(s.indexOf(':'))));
          }
        }
        if (!inWindow.isEmpty()) {
          line("  %s %s", key, inWindow.size() > 12 ? inWindow.subList(0, 12) + "..." : inWindow);
        }
      }
    }
    line("== keys");
    for (var entry : counts.entrySet()) {
      var key = entry.getKey();
      if (key.contains("AutoAlign") || key.contains("Trailblazer3/")) {
        line("  %s records=%d", key, entry.getValue());
      }
    }
  }

  @Test
  void run() throws Exception {
    String scenario = System.getenv("SIM_SCENARIO");
    long startMicros = System.currentTimeMillis();
    assertThat(HAL.initialize(500, 0)).isTrue();
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(
        "red".equals(System.getenv("SIM_ALLIANCE"))
            ? AllianceStationID.Red1
            : AllianceStationID.Blue1);
    ds(false, false);
    robot = new HarnessRobot();
    robot.robotInit();
    nextLoopNanos = System.nanoTime();

    if (scenario.startsWith("auto:")) {
      runAuto(scenario.substring("auto:".length()));
    } else if (scenario.equals("align")) {
      runAlign();
    } else {
      throw new IllegalArgumentException(scenario);
    }

    ds(false, false);
    runFor(0.5);
    DataLogManager.getLog().flush();
    Thread.sleep(1000);
    DataLogManager.getLog().flush();
    summarizeLog(startMicros);
    Files.writeString(
        Path.of(System.getenv().getOrDefault("SIM_OUT", "build/sim-summary.txt")), out);
    assertThat(failures).isEmpty();
  }
}
