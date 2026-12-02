package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;

import com.team581.trailblazer3.Trailblazer;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.hal.AllianceStationID;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.Hardware;
import frc.robot.config.CompAutoField;
import frc.robot.conveyor.Conveyor;
import frc.robot.deploy.Deploy;
import frc.robot.feeder.Feeder;
import frc.robot.health.HealthManager;
import frc.robot.hub_activity.HubActivity;
import frc.robot.imu.Imu;
import frc.robot.intake.Intake;
import frc.robot.localization.Localization;
import frc.robot.power_manager.PowerManager;
import frc.robot.robot_manager.RobotManager;
import frc.robot.robot_manager.hopper_manager.HopperManager;
import frc.robot.shooter.Shooter;
import frc.robot.shooter_hood.ShooterHood;
import frc.robot.swerve.Swerve;
import frc.robot.vision.CameraConfigs;
import frc.robot.vision.Vision;
import frc.robot.vision.limelight.Limelight;
import frc.robot.vision.limelight.LimelightState;
import java.util.concurrent.Executor;
import java.util.concurrent.atomic.AtomicInteger;
import java.util.function.DoubleSupplier;

/** One simulated robot shared by the auto and auto align tests. */
public final class TestRobot {
  private static final class Holder {
    static final AtomicInteger HOOD_HOMING_REQUESTS = new AtomicInteger();
    static ShooterHood shooterHood;
    static final RobotManager ROBOT_MANAGER = create();

    private static RobotManager create() {
      assertThat(HAL.initialize(500, 0)).isTrue();
      var hardware = new Hardware();
      var shooterLimelight = new Limelight("shooter", LimelightState.TAGS, CameraConfigs.SHOOTER);
      var leftLimelight = new Limelight("left", LimelightState.TAGS, CameraConfigs.LEFT);
      var rightLimelight = new Limelight("right", LimelightState.TAGS, CameraConfigs.RIGHT);
      var health = new HealthManager(shooterLimelight, leftLimelight, rightLimelight);
      var imu = new Imu(hardware.drivetrain);
      var swerve = new Swerve(hardware.drivetrain, health, hardware.driverController);
      imu.setDriveStateSupplier(swerve::getDriveState);
      shooterHood =
          new ShooterHood(hardware.shooterHoodMotor) {
            @Override
            public void homingRequest() {
              HOOD_HOMING_REQUESTS.incrementAndGet();
              super.homingRequest();
            }
          };
      var shooter =
          new Shooter(
              hardware.shooterTopLeftMotor,
              hardware.shooterTopRightMotor,
              hardware.shooterBottomLeftMotor,
              hardware.shooterBottomRightMotor);
      var intake = new Intake(hardware.intakeLeftMotor, hardware.intakeRightMotor);
      var deploy = new Deploy(hardware.deployDifferentialMechanism);
      var vision = new Vision(imu, shooterLimelight, leftLimelight, rightLimelight);
      var localization = new Localization(swerve, hardware.drivetrain, vision, imu);
      var feeder = new Feeder(hardware.feederTopMotor, hardware.feederBottomMotor);
      var conveyor = new Conveyor(hardware.conveyorTopMotor, hardware.conveyorBottomMotor);
      var powerManager =
          new PowerManager(shooter, intake, deploy, shooterHood, feeder, conveyor, swerve);
      var hopperManager =
          new HopperManager(
              deploy, intake, conveyor, feeder, hardware.hopperCANRange, hardware.towerSensor);
      return new RobotManager(
          hopperManager,
          shooterHood,
          localization,
          swerve,
          shooter,
          vision,
          hardware.driverController,
          health,
          new HubActivity(),
          hardware,
          powerManager);
    }
  }

  /** Sets the alliance autos and auto align read from the driver station. */
  public static void alliance(Alliance alliance) {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAllianceStationId(
        alliance == Alliance.Red ? AllianceStationID.Red1 : AllianceStationID.Blue1);
    DriverStationSim.notifyNewData();
    DriverStation.refreshData();
  }

  /** The shared simulated robot, reset to idle. */
  public static RobotManager robotManager() {
    var robot = Holder.ROBOT_MANAGER;
    robot.idleRequest();
    robot.cancelIntakeRequest();
    robot.hopperManager.setWantsSafeStow(false);
    robot.powerManager.idleRequest();
    return robot;
  }

  /** A Trailblazer that plans immediately, on the calling thread. */
  public static Trailblazer trailblazer(DoubleSupplier clock) {
    return trailblazer(clock, Runnable::run);
  }

  public static Trailblazer trailblazer(DoubleSupplier clock, Executor pathThread) {
    return new Trailblazer(TrailblazerConfig.COMP_BOT, CompAutoField.CLEARANCE, clock, pathThread);
  }

  static int hoodHomingRequests() {
    return Holder.HOOD_HOMING_REQUESTS.get();
  }

  static ShooterHood shooterHood() {
    robotManager();
    return Holder.shooterHood;
  }

  private TestRobot() {}
}
