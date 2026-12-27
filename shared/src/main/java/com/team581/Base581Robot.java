package com.team581;

import com.ctre.phoenix6.SignalLogger;
import com.team581.util.scheduling.SubsystemExecutionSequencer;
import com.team581.util.tuning.ElasticLayoutUtil;
import dev.doglog.DogLog;
import dev.doglog.DogLogOptions;
import edu.wpi.first.networktables.MultiSubscriber;
import edu.wpi.first.networktables.NetworkTableInstance;
import edu.wpi.first.util.datalog.DataLog;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DataLogManager;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.TimedRobot;
import edu.wpi.first.wpilibj.event.BooleanEvent;
import edu.wpi.first.wpilibj.event.EventLoop;
import java.io.IOException;
import java.util.Properties;
import org.jspecify.annotations.Nullable;

public abstract class Base581Robot extends TimedRobot {
  private static final String FINALIZE_INIT_FAULT = "Robot finalizeInit() never called";
  private static @Nullable MultiSubscriber visionNtSchemaSubscriber = null;

  /** Logs which code snapshot this jar was built from. See docs/code-snapshots.md. */
  private static void logCodeSnapshot() {
    var snapshot = new Properties();
    try (var stream = Base581Robot.class.getResourceAsStream("/code-snapshot.properties")) {
      if (stream != null) {
        snapshot.load(stream);
      }
    } catch (IOException e) {
      DriverStation.reportWarning("Couldn't read code snapshot: " + e.getMessage(), false);
    }

    DogLog.log("Metadata/CodeSnapshot/ID", snapshot.getProperty("id", ""));
    DogLog.log("Metadata/CodeSnapshot/SHA", snapshot.getProperty("sha", ""));
    DogLog.log("Metadata/CodeSnapshot/Kind", snapshot.getProperty("kind", ""));
  }

  private static synchronized void registerVisionNtLogging() {
    if (visionNtSchemaSubscriber == null) {
      visionNtSchemaSubscriber =
          startVisionNtLogging(NetworkTableInstance.getDefault(), DataLogManager.getLog());
    }
  }

  static MultiSubscriber startVisionNtLogging(NetworkTableInstance nt, DataLog log) {
    nt.startEntryDataLog(log, "/Spot/", "NT:/Spot/");
    nt.startEntryDataLog(log, "/.schema/", "/.schema/");
    return new MultiSubscriber(nt, new String[] {"/.schema/"});
  }

  protected final EventLoop buttonBindingsLoop = new EventLoop();

  /** A {@link BooleanEvent} that is true when the robot is enabled. */
  protected final BooleanEvent enabledEvent =
      new BooleanEvent(buttonBindingsLoop, DriverStation::isEnabled);

  private boolean isInitialized = false;

  public Base581Robot() {
    DriverStation.silenceJoystickConnectionWarning(RobotBase.isSimulation());

    SignalLogger.start();

    DogLog.setOptions(
        new DogLogOptions()
            .withCaptureDs(true)
            .withNtPublish(GlobalConfig.IS_DEVELOPMENT)
            .withNtTunables(GlobalConfig.IS_DEVELOPMENT)
            .withLogEntryQueueCapacity(4096)
            .withUseLogThread(true));

    registerVisionNtLogging();

    DogLog.log("Metadata/RoborioSerialNumber", RobotController.getSerialNumber());

    ElasticLayoutUtil.onBoot();

    RobotController.setBrownoutVoltage(5.5);
  }

  @Override
  public void autonomousInit() {
    ElasticLayoutUtil.onEnable();
  }

  @Override
  public void disabledInit() {
    ElasticLayoutUtil.onDisable();
  }

  @Override
  public void robotInit() {
    if (!isInitialized) {
      DogLog.logFault(FINALIZE_INIT_FAULT);
    }
  }

  @Override
  public void robotPeriodic() {
    DogLog.timeEnd("Scheduler/TimeSinceLastLoop");
    DogLog.time("Scheduler/TimeSinceLastLoop");

    DogLog.time("Scheduler/ButtonBindingsLoop");
    buttonBindingsLoop.poll();
    DogLog.timeEnd("Scheduler/ButtonBindingsLoop");

    SubsystemExecutionSequencer.periodic();

    if (DriverStation.isDisabled() && RobotController.getBatteryVoltage() < 12.5) {
      DogLog.logFault("Battery voltage low", AlertType.kWarning);
    } else {
      DogLog.clearFault("Battery voltage low");
    }
  }

  @Override
  public void teleopInit() {
    ElasticLayoutUtil.onEnable();
  }

  protected abstract void configureBindings();

  /** Must be called by subclasses to finalize initialization */
  protected void finalizeInit() {
    isInitialized = true;
    DogLog.clearFault(FINALIZE_INIT_FAULT);

    configureBindings();
  }

  protected void logMetadata(
      String mavenName,
      String buildDate,
      String gitSha,
      String gitDate,
      String gitBranch,
      int gitDirty) {
    DogLog.log("Metadata/ProjectName", mavenName);
    DogLog.log("Metadata/BuildDate", buildDate);
    DogLog.log("Metadata/GitSHA", gitSha);
    DogLog.log("Metadata/GitDate", gitDate);
    DogLog.log("Metadata/GitBranch", gitBranch);

    switch (gitDirty) {
      case 0 -> DogLog.log("Metadata/GitDirty", "All changes committed");
      case 1 -> DogLog.log("Metadata/GitDirty", "Uncommitted changes");
      default -> DogLog.log("Metadata/GitDirty", "Unknown");
    }

    logCodeSnapshot();
  }
}
