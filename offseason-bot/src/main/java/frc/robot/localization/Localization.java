package frc.robot.localization;

import static edu.wpi.first.units.Units.Degrees;

import com.ctre.phoenix6.Utils;
import com.team581.autos.StuckOnBallRecovery;
import com.team581.math.MathHelpers;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Pose3d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Rotation3d;
import edu.wpi.first.math.geometry.Translation3d;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.RobotBase;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.config.FeatureFlags;
import frc.robot.generated.RobotTunerConstants.TunerSwerveDrivetrain;
import frc.robot.imu.Imu;
import frc.robot.swerve.Swerve;
import frc.robot.util.scheduling.SubsystemPriority;
import frc.robot.vision.Vision;
import frc.robot.vision.VisionMeasurement;
import java.util.ArrayList;
import java.util.List;
import java.util.Optional;

public class Localization extends StateMachineSubsystem<LocalizationState> {
  // Heading comes from the gyro; vision only corrects translation.
  private static final double VISION_HEADING_STD = 1e6;
  // The correction is already fused, so the estimator takes it whole.
  private static final double CORRECTION_STD = 1e-6;

  public final Imu imu;
  private final Swerve swerve;
  private final TunerSwerveDrivetrain drivetrain;
  private final Vision vision;

  private final VisionCorrection correction = new VisionCorrection();

  private Pose2d robotPose = Pose2d.kZero;

  private double lastVisionLoopTimestamp = Double.NaN;

  // Set from the tunable's notifier thread, applied on the main loop
  private volatile double pendingHeadingResetDegrees = Double.NaN;

  public Localization(Swerve swerve, TunerSwerveDrivetrain drivetrain, Vision vision, Imu imu) {
    super(SubsystemPriority.LOCALIZATION, LocalizationState.DEFAULT_STATE);
    this.swerve = swerve;
    this.vision = vision;
    this.drivetrain = drivetrain;
    this.imu = imu;
    lastVisionLoopTimestamp = Timer.getFPGATimestamp();

    DogLog.tunable(
        "Localization/ResetHeadingDegrees",
        0.0,
        Degrees,
        degrees -> pendingHeadingResetDegrees = degrees);
  }

  public Pose2d getLookaheadPose(double lookahead) {
    var current = getPose();
    var velocity = swerve.getFieldRelativeSpeeds();
    var x = current.getX() + velocity.vxMetersPerSecond * lookahead;
    var y = current.getY() + velocity.vyMetersPerSecond * lookahead;
    var theta =
        current
            .getRotation()
            .plus(Rotation2d.fromRadians(velocity.omegaRadiansPerSecond * lookahead));

    return new Pose2d(x, y, theta);
  }

  public Pose2d getPose() {
    return robotPose;
  }

  public Pose2d getPose(double timestamp) {
    var newTimestamp = Utils.fpgaToCurrentTime(timestamp);
    return drivetrain.samplePoseAt(newTimestamp).orElseGet(this::getPose);
  }

  public double getTrustFactor() {
    return correction.deviation();
  }

  public boolean isLost() {
    // Bypass trust factor checks in simulation, since we don't have simulated cameras
    if (RobotBase.isSimulation()) {
      return false;
    }
    return correction.isLost();
  }

  public boolean isTrustworthy() {
    // Bypass trust factor checks in simulation, since we don't have simulated cameras
    if (RobotBase.isSimulation()) {
      return true;
    }
    return correction.isTrustworthy();
  }

  /** Odometry, without vision corrections, at an FPGA timestamp. */
  public Optional<Pose2d> odometryAt(double timestamp) {
    double time = Utils.fpgaToCurrentTime(timestamp);
    return drivetrain.samplePoseAt(time).map(pose -> correction.odometry(pose, time));
  }

  public void resetPose(Pose2d estimatedPose) {
    drivetrain.resetPose(estimatedPose);
    resetVisionHistory(true);
  }

  @Override
  public void whileInState(LocalizationState currentState) {
    DogLog.log("Localization/EstimatedPose", getPose());
    DogLog.log("Localization/TrustFactor", getTrustFactor());
    DogLog.log("Localization/VisionCorrection", correction.get());
    DogLog.log("Vision/Spot/PoseTrustworthy", isTrustworthy());

    if (DriverStation.isAutonomous()
        && (FeatureFlags.UNBEACH_AUTO_IRL.getAsBoolean()
            || FeatureFlags.UNBEACH_AUTO_SIM_ONLY.getAsBoolean())) {
      DogLog.log(
          "Imu/RobotPoseWithTilt",
          new Pose3d(
              new Translation3d(robotPose.getX(), robotPose.getY(), 0.0),
              new Rotation3d(
                  Math.toRadians(imu.getRoll()),
                  Math.toRadians(imu.getPitch()),
                  robotPose.getRotation().getRadians())));
      DogLog.log(
          "Imu/BeachedRecovery/RecoveryPose",
          StuckOnBallRecovery.getRecoveryPose(
              robotPose,
              Rotation2d.fromDegrees(imu.getPitch()),
              Rotation2d.fromDegrees(imu.getRoll())));
      DogLog.log(
          "Imu/BeachedRecovery/StuckOnBall",
          StuckOnBallRecovery.stuckOnBall(imu.getPitch(), imu.getRoll()));
    }
  }

  public void zeroGyro() {
    drivetrain.seedFieldCentric();
    resetVisionHistory(false);
  }

  private void ingestMeasurements(List<VisionMeasurement> results, double now, double speedMps) {
    var frames = new ArrayList<VisionCorrection.Frame>(results.size());
    for (var result : results) {
      // Measurements are at most a quarter second old, so the speed now stands in for the speed
      // since capture. Drift since capture still applies to the pose now.
      double distanceSinceCapture = speedMps * Math.max(0., now - result.timestamp());
      frames.add(
          new VisionCorrection.Frame(
              result.camera(),
              result.offset(),
              result.std() + distanceSinceCapture * VisionCorrection.DRIFT_PER_M));
    }
    correction.update(frames);
    DogLog.log("Localization/VisionFrames", frames.size());

    var state = drivetrain.getState();
    robotPose = correction.pose(state.Pose, state.Timestamp);
    correction
        .measurementToSend(state.Pose, state.Timestamp)
        .ifPresent(pose ->
            drivetrain.addVisionMeasurement(
                pose,
                state.Timestamp,
                VecBuilder.fill(CORRECTION_STD, CORRECTION_STD, VISION_HEADING_STD)));
  }

  private void resetVisionHistory(boolean seeded) {
    double now = Timer.getFPGATimestamp();
    vision.reset(now);
    correction.reset(seeded);
    lastVisionLoopTimestamp = now;
    robotPose = drivetrain.getState().Pose;
  }

  @Override
  protected void collectInputs() {
    double headingResetDegrees = pendingHeadingResetDegrees;
    if (Double.isFinite(headingResetDegrees)) {
      pendingHeadingResetDegrees = Double.NaN;
      drivetrain.resetRotation(Rotation2d.fromDegrees(headingResetDegrees));
      resetVisionHistory(false);
    }

    double now = vision.tickTime();
    double speedMps = MathHelpers.getLinearVelocity(drivetrain.getState().Speeds);
    double elapsed =
        Double.isFinite(lastVisionLoopTimestamp) ? Math.max(0., now - lastVisionLoopTimestamp) : 0.;
    correction.drive(speedMps * elapsed);
    lastVisionLoopTimestamp = now;
    ingestMeasurements(vision.drainMeasurements(), now, speedMps);
  }
}
