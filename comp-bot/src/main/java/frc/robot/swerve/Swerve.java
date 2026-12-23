package frc.robot.swerve;

import static edu.wpi.first.units.Units.MetersPerSecond;
import static edu.wpi.first.units.Units.RotationsPerSecond;
import static edu.wpi.first.units.Units.Seconds;

import com.ctre.phoenix6.Utils;
import com.ctre.phoenix6.swerve.SwerveDrivetrain.SwerveDriveState;
import com.ctre.phoenix6.swerve.SwerveModule.DriveRequestType;
import com.ctre.phoenix6.swerve.SwerveModule.SteerRequestType;
import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.ctre.phoenix6.swerve.utility.PhoenixPIDController;
import com.team581.math.CircularFilter;
import com.team581.math.MathHelpers;
import com.team581.mechanisms.PowerManaged;
import com.team581.swerve.SwerveAssist;
import com.team581.swerve.XboxControllerDriveSource;
import com.team581.trailblazer3.ModuleSnapshot;
import com.team581.trailblazer3.TickResult.VelocityStep;
import com.team581.util.FieldUtil;
import com.team581.util.FmsUtil;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.Matrix;
import edu.wpi.first.math.VecBuilder;
import edu.wpi.first.math.filter.Debouncer;
import edu.wpi.first.math.filter.SlewRateLimiter;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.wpilibj.Alert.AlertType;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Notifier;
import edu.wpi.first.wpilibj.RobotController;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.config.DSOptions;
import frc.robot.config.FeatureFlags;
import frc.robot.config.RobotKind;
import frc.robot.generated.CompTunerConstants;
import frc.robot.generated.PracticeTunerConstants;
import frc.robot.generated.PracticeTunerConstants.TunerSwerveDrivetrain;
import frc.robot.health.HealthManager;
import frc.robot.util.AimParameterUtil.AimingParameters;
import frc.robot.util.scheduling.SubsystemPriority;
import java.util.Optional;
import java.util.concurrent.ForkJoinPool;
import org.jspecify.annotations.Nullable;

@SuppressWarnings("unused")
public class Swerve extends StateMachineSubsystem<SwerveState> implements PowerManaged {

  /** Who chose the speeds autonomous and auto align last sent. */
  public enum TrajectoryOwner {
    /** Nothing: the command is zero. */
    NONE,
    /** Trailblazer, sent at once. */
    DIRECT,
    /** Trailblazer on the first loop of autonomous, sent at once instead of ramping from rest. */
    FIRST_ENABLED,
    /** Trailblazer, ramped over the loop. */
    INTERPOLATED,
    /** Crossing a bump, which replaces part of Trailblazer's speeds. */
    BUMP
  }

  /** Which kind of request the drivetrain runs, for telemetry. */
  private enum AppliedRequest {
    DRIVER,
    /** Someone else's speeds, with swerve turning the robot toward its own aim. */
    AIM,
    TRAJECTORY,
    INTERPOLATED_TRAJECTORY,
    X_LOCK
  }

  private static final double DYNAMIC_CENTER_OF_ROTATION_TRIGGER_TOLERANCE_DEGREES = 10.0;

  private static final DoubleSubscriber DRIVER_WANTS_SOTM_DELAY =
      DogLog.tunable("Swerve/DriverWantsSotmDelay", 0.3, Seconds);

  public static final double TRANSLATION_STD_DEV = 0.01;

  public static final double MAX_LINEAR_RATE = 4.75;

  private static final double LOOSE_TOLERANCE = 45.0;
  // TODO(simonstoryparker): make separate ones for scoring
  private static final DoubleSubscriber MAX_LINEAR_RATE_SCORING =
      DogLog.tunable("Swerve/MaxLinearRateScoring", 1.5, MetersPerSecond);

  // TODO(simonstoryparker): make separate ones for scoring
  private static final DoubleSubscriber MAX_LINEAR_RATE_FEEDING =
      DogLog.tunable("Swerve/MaxLinearRateFeeding", 4.0, MetersPerSecond);

  private static final DoubleSubscriber MAX_ANGULAR_RATE_SHOOTING =
      DogLog.tunable("Swerve/MaxAngularRateShootingRot", 4.0, RotationsPerSecond);

  private static final double MAX_ANGULAR_RATE = Units.rotationsToRadians(4.0);
  public static final Rotation2d TELEOP_MAX_ANGULAR_RATE = Rotation2d.fromRotations(2);
  private static final double SIM_LOOP_PERIOD = Units.millisecondsToSeconds(5);

  public static final PhoenixPIDController ORIGINAL_HEADING_PID =
      new PhoenixPIDController(15, 0, 0);

  private static final double MIN_AIMED_TOLERANCE = 2.0;

  private boolean useLooseTolerance = false;

  private @Nullable SwerveRequest lastAppliedRequest;

  private final CircularFilter lastDriveDirectionFilter = new CircularFilter(1);

  private final SlewRateLimiter maxLinearVelocityRateLimiter =
      new SlewRateLimiter(100.0, -10.0, MAX_LINEAR_RATE);

  private final SlewRateLimiter maxAngularVelocityRateLimiter = new SlewRateLimiter(5.0);
  public final TunerSwerveDrivetrain drivetrain;

  private final XboxControllerDriveSource teleopDriveSource;

  /** Requests open-loop velocity in the driver perspective. */
  private final SwerveRequest.FieldCentric driverPerspective =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(DriveRequestType.OpenLoopVoltage)
          .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
          .withDeadband(0.07)
          .withRotationalDeadband(0.05);

  /** Requests driver-relative translation while aiming at an absolute heading. */
  private final SwerveRequest.FieldCentricFacingAngle drivePerspectiveSnaps =
      new SwerveRequest.FieldCentricFacingAngle()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withForwardPerspective(ForwardPerspectiveValue.OperatorPerspective)
          .withDeadband(0.07)
          .withRotationalDeadband(0.0)
          .withHeadingPID(
              ORIGINAL_HEADING_PID.getP(), ORIGINAL_HEADING_PID.getI(), ORIGINAL_HEADING_PID.getD())
          .withMaxAbsRotationalRate(MAX_ANGULAR_RATE);

  private final SwerveRequest.FieldCentric trajectory =
      new SwerveRequest.FieldCentric()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
          .withDeadband(0)
          .withRotationalDeadband(0);

  private final InterpolatedTrajectoryRequest interpolatedTrajectory =
      new InterpolatedTrajectoryRequest();

  /** Requests Blue-alliance field-centric translation while aiming at a Blue-alliance heading. */
  private final SwerveRequest.FieldCentricFacingAngle fieldCentricSnaps =
      new SwerveRequest.FieldCentricFacingAngle()
          .withDriveRequestType(DriveRequestType.Velocity)
          .withForwardPerspective(ForwardPerspectiveValue.BlueAlliance)
          .withDeadband(0)
          .withRotationalDeadband(0)
          .withHeadingPID(
              ORIGINAL_HEADING_PID.getP(), ORIGINAL_HEADING_PID.getI(), ORIGINAL_HEADING_PID.getD())
          .withMaxAbsRotationalRate(MAX_ANGULAR_RATE);

  private ChassisSpeeds trajectoryCommand = new ChassisSpeeds();
  private boolean hasTrajectoryCommand;

  private final SwerveRequest.SwerveDriveBrake xRequest =
      new SwerveRequest.SwerveDriveBrake().withSteerRequestType(SteerRequestType.MotionMagicExpo);

  private final HealthManager health;

  private double lastSimTime;
  private @Nullable Notifier simNotifier = null;

  private SwerveDriveState drivetrainState = new SwerveDriveState();
  private ChassisSpeeds robotRelativeSpeeds = new ChassisSpeeds();
  private ChassisSpeeds fieldRelativeSpeeds = new ChassisSpeeds();

  private double scoringAngle = 0.0;
  private Rotation2d scoringAngleRotation = Rotation2d.kZero;
  private double scoringTolerance = 0.0;
  private double scoringFeedForward = 0.0;

  private double feedingAngle = 0.0;
  private Rotation2d feedingAngleRotation = Rotation2d.kZero;
  private double feedingTolerance = 0.0;
  private double feedingFeedForward = 0.0;

  private double currentMaxLinearRate = MAX_LINEAR_RATE;
  private double currentMaxAngularRate = TELEOP_MAX_ANGULAR_RATE.getRotations();
  private Rotation2d currentMaxAngularRateRotation = TELEOP_MAX_ANGULAR_RATE;

  private boolean ableToBumpAssist = false;

  private final Debouncer X_SWERVE_DEBOUNCER = new Debouncer(0.3);
  private boolean ableToXSwerve = false;

  private boolean driverWantsSotm = false;

  private boolean driverStillDecidingSotm = false;

  private TrajectoryOwner trajectoryOwner = TrajectoryOwner.NONE;
  private @Nullable TrajectoryOwner loggedTrajectoryOwner;
  private @Nullable AppliedRequest loggedRequest;
  private @Nullable ModuleSnapshot moduleSnapshot;

  public Swerve(
      TunerSwerveDrivetrain drivetrain, HealthManager health, XboxController driverController) {
    super(SubsystemPriority.SWERVE, SwerveState.MANUAL);
    this.drivetrain = drivetrain;
    this.health = health;
    // Loads and compiles the trajectory request off the main loop before autonomous.
    ForkJoinPool.commonPool().execute(InterpolatedTrajectoryRequest::warmUp);

    if (Utils.isSimulation()) {
      startSimThread();
    }

    drivetrain.setStateStdDevs(
        new Matrix<>(VecBuilder.fill(TRANSLATION_STD_DEV, TRANSLATION_STD_DEV, 0.002)));

    this.teleopDriveSource =
        new XboxControllerDriveSource(
            driverController, Swerve.MAX_LINEAR_RATE, Swerve.TELEOP_MAX_ANGULAR_RATE);
  }

  @Override
  public void applyCurrentLimits(double supplyCurrentLimit) {
    drivetrain
        .getModule(0)
        .getDriveMotor()
        .getConfigurator()
        .apply(
            (RobotKind.IS_COMP_BOT
                    ? CompTunerConstants.FrontLeft.DriveMotorInitialConfigs.CurrentLimits
                    : PracticeTunerConstants.FrontLeft.DriveMotorInitialConfigs.CurrentLimits)
                .clone()
                .withSupplyCurrentLimit(supplyCurrentLimit)
                .withSupplyCurrentLimitEnable(true));
    drivetrain
        .getModule(1)
        .getDriveMotor()
        .getConfigurator()
        .apply(
            (RobotKind.IS_COMP_BOT
                    ? CompTunerConstants.FrontRight.DriveMotorInitialConfigs.CurrentLimits
                    : PracticeTunerConstants.FrontRight.DriveMotorInitialConfigs.CurrentLimits)
                .clone()
                .withSupplyCurrentLimit(supplyCurrentLimit)
                .withSupplyCurrentLimitEnable(true));
    drivetrain
        .getModule(2)
        .getDriveMotor()
        .getConfigurator()
        .apply(
            (RobotKind.IS_COMP_BOT
                    ? CompTunerConstants.BackLeft.DriveMotorInitialConfigs.CurrentLimits
                    : PracticeTunerConstants.BackLeft.DriveMotorInitialConfigs.CurrentLimits)
                .clone()
                .withSupplyCurrentLimit(supplyCurrentLimit)
                .withSupplyCurrentLimitEnable(true));

    drivetrain
        .getModule(3)
        .getDriveMotor()
        .getConfigurator()
        .apply(
            (RobotKind.IS_COMP_BOT
                    ? CompTunerConstants.BackRight.DriveMotorInitialConfigs.CurrentLimits
                    : PracticeTunerConstants.BackRight.DriveMotorInitialConfigs.CurrentLimits)
                .clone()
                .withSupplyCurrentLimit(supplyCurrentLimit)
                .withSupplyCurrentLimitEnable(true));
  }

  public void clearTrajectoryCommand() {
    setDirectTrajectoryCommand(new ChassisSpeeds(), TrajectoryOwner.NONE);
    hasTrajectoryCommand = false;
  }

  public boolean driverStillDecidingSotm() {
    return driverStillDecidingSotm;
  }

  public boolean driverWantsSotm() {
    return driverWantsSotm;
  }

  public void feedRequest(AimingParameters feedingParameters) {
    setFeedingAngle(feedingParameters.goalAngle());
    feedingTolerance =
        MathUtil.clamp(
            feedingParameters.swerveTolerance(), MIN_AIMED_TOLERANCE, Double.POSITIVE_INFINITY);
    feedingFeedForward = feedingParameters.swerveFeedForwardRadians();
    setStateFromRequest(SwerveState.FEED);
  }

  public SwerveDriveState getDriveState() {
    return drivetrainState;
  }

  public ChassisSpeeds getFieldRelativeSpeeds() {
    return fieldRelativeSpeeds;
  }

  public SwerveGoalStatus getGoalStatus() {
    return switch (getState()) {
      case WARMUP_SCORE, SCORE ->
          MathUtil.isNear(
                  drivetrainState.Pose.getRotation().getDegrees(),
                  scoringAngle,
                  scoringTolerance,
                  -180.0,
                  180.0)
              ? SwerveGoalStatus.READY
              : SwerveGoalStatus.WRONG_ANGLE;
      case WARMUP_FEED, FEED ->
          MathUtil.isNear(
                  drivetrainState.Pose.getRotation().getDegrees(),
                  feedingAngle,
                  useLooseTolerance ? LOOSE_TOLERANCE : feedingTolerance,
                  -180,
                  180)
              ? SwerveGoalStatus.READY
              : SwerveGoalStatus.WRONG_ANGLE;
      default -> SwerveGoalStatus.NOT_AIMING;
    };
  }

  public SwerveGoalStatus getGoalStatus(double lookaheadTime) {
    switch (getState()) {
      case WARMUP_SCORE, SCORE, WARMUP_FEED, FEED -> {}
      default -> {
        return getGoalStatus();
      }
    }

    Rotation2d currentRotation = drivetrainState.Pose.getRotation();
    double angularVelocity = drivetrainState.Speeds.omegaRadiansPerSecond; // Radians per second

    var targetAngleDegrees = getTargetAngleDegrees();
    var toleranceDegrees = getToleranceDegrees();

    Rotation2d targetRotation = Rotation2d.fromDegrees(targetAngleDegrees);

    // Calculate the shortest signed angular distance from current to target
    double deltaAngleToGoal = targetRotation.minus(currentRotation).getRadians(); // Radians

    // If already within tolerance, we are at the goal
    if (MathUtil.isNear(0, deltaAngleToGoal, Math.toRadians(toleranceDegrees))) {
      return SwerveGoalStatus.READY;
    }

    // Check if we are moving towards the goal and will reach or pass it
    // Moving towards if the signs of angularVelocity and deltaAngleToGoal are the same
    // (or if one is zero, but deltaAngleToGoal is not zero here)
    if (Math.signum(angularVelocity) == Math.signum(deltaAngleToGoal)) {
      // Calculate the magnitude of rotation in lookahead time
      double rotationMagnitudeInLookahead = Math.abs(angularVelocity * lookaheadTime);

      // We reach or pass if the rotation magnitude is greater than or equal to the remaining
      // distance
      // (minus tolerance, since we just need to get within tolerance of the goal)
      if (rotationMagnitudeInLookahead
          >= (Math.abs(deltaAngleToGoal) - Math.toRadians(toleranceDegrees))) {
        return SwerveGoalStatus.READY;
      }
    }

    // If not at goal, not moving towards it, or not reaching it, then not at or past
    return SwerveGoalStatus.WRONG_ANGLE;
  }

  /** The wheels and robot speeds as last measured, or null before the first measurement. */
  public @Nullable ModuleSnapshot getModuleSnapshot() {
    return moduleSnapshot;
  }

  public ChassisSpeeds getRequestedSpeeds() {
    if (DriverStation.isAutonomous() || getState() == SwerveState.TRAJECTORY) {
      return trajectoryCommand;
    }
    return teleopDriveSource.getRequestedSpeeds();
  }

  public ChassisSpeeds getRobotRelativeSpeeds() {
    return robotRelativeSpeeds;
  }

  public boolean isMovingBeyondSafeSpeed() {
    var currentSpeeds = getFieldRelativeSpeeds();

    return MathHelpers.getLinearVelocity(currentSpeeds) > currentMaxLinearRate;
  }

  public boolean isNear(double angle, double tolerance) {
    return MathUtil.isNear(
        drivetrainState.Pose.getRotation().getDegrees(), angle, tolerance, -180.0, 180.0);
  }

  /** Returns the request most recently sent to the drivetrain, for tests and diagnostics. */
  public @Nullable SwerveRequest lastAppliedRequest() {
    return lastAppliedRequest;
  }

  public void normalDriveRequest() {
    setStateFromRequest(SwerveState.MANUAL);
  }

  public void scoreRequest(AimingParameters scoringParameters) {
    setScoringAngle(scoringParameters.goalAngle());
    scoringTolerance =
        MathUtil.clamp(
            scoringParameters.swerveTolerance(), MIN_AIMED_TOLERANCE, Double.POSITIVE_INFINITY);
    scoringFeedForward = scoringParameters.swerveFeedForwardRadians();
    setStateFromRequest(SwerveState.SCORE);
  }

  public void setDirectTrajectoryCommand(ChassisSpeeds speeds, TrajectoryOwner owner) {
    trajectoryOwner = owner;
    interpolatedTrajectory.setDirect(speeds);
    trajectoryCommand = speeds;
    hasTrajectoryCommand = true;
  }

  public void setTrajectoryCommand(ChassisSpeeds speeds) {
    setDirectTrajectoryCommand(speeds, TrajectoryOwner.DIRECT);
  }

  public void setTrajectoryCommand(ChassisSpeeds speeds, VelocityStep step) {
    if (step.durationSeconds() <= 0) {
      setDirectTrajectoryCommand(speeds, TrajectoryOwner.DIRECT);
      return;
    }
    interpolatedTrajectory.setStep(step, speeds, Utils.getCurrentTimeSeconds());
    trajectoryOwner =
        interpolatedTrajectory.hasStep() ? TrajectoryOwner.INTERPOLATED : TrajectoryOwner.DIRECT;
    trajectoryCommand = speeds;
    hasTrajectoryCommand = true;
  }

  public void setUseLooseTolerance(boolean value) {
    useLooseTolerance = value;
  }

  /**
   * The heading swerve aims for while scoring or feeding, which Trailblazer should drive toward
   * instead of its planned headings; null when swerve is not aiming.
   */
  public @Nullable Rotation2d trajectoryHeadingOverride() {
    return switch (getState()) {
      case WARMUP_SCORE, SCORE -> scoringAngleRotation;
      case WARMUP_FEED, FEED -> feedingAngleRotation;
      default -> null;
    };
  }

  /**
   * Hands the drivetrain to Trailblazer 3 commands while teleop-enabled. Commands still arrive
   * through {@link #setTrajectoryCommand(ChassisSpeeds, VelocityStep)}; release with {@link
   * #normalDriveRequest()}.
   */
  public void trajectoryRequest() {
    setStateFromRequest(SwerveState.TRAJECTORY);
  }

  public void warmupFeedRequest(AimingParameters feedingParameters) {
    setFeedingAngle(feedingParameters.goalAngle());
    feedingTolerance =
        MathUtil.clamp(
            feedingParameters.swerveTolerance(), MIN_AIMED_TOLERANCE, Double.POSITIVE_INFINITY);
    feedingFeedForward = feedingParameters.swerveFeedForwardRadians();
    setStateFromRequest(SwerveState.WARMUP_FEED);
  }

  public void warmupScoreRequest(AimingParameters scoringParameters) {
    setScoringAngle(scoringParameters.goalAngle());
    scoringTolerance =
        MathUtil.clamp(
            scoringParameters.swerveTolerance(), MIN_AIMED_TOLERANCE, Double.POSITIVE_INFINITY);
    scoringFeedForward = scoringParameters.swerveFeedForwardRadians();
    setStateFromRequest(SwerveState.WARMUP_SCORE);
  }

  @Override
  public void whileInState(SwerveState currentState) {
    drivetrain.setOperatorPerspectiveForward(
        FmsUtil.isRedAlliance() ? Rotation2d.k180deg : Rotation2d.kZero);

    if (DriverStation.isAutonomous()) {
      var speeds = getRequestedSpeeds();
      if (DriverStation.isAutonomousEnabled() && currentState != SwerveState.MANUAL) {
        if (interpolatedTrajectory.hasStep()) {
          interpolatedTrajectory.setDirect(speeds);
        }
        if (ableToXSwerve) {
          DogLog.timestamp("Swerve/XSwerveActive");
          setControl(xRequest);
        } else {
          DogLog.timestamp("Swerve/TryingToAim");
          boolean scoring =
              currentState == SwerveState.WARMUP_SCORE || currentState == SwerveState.SCORE;
          setControl(
              fieldCentricSnaps
                  .withVelocityX(speeds.vxMetersPerSecond)
                  .withVelocityY(speeds.vyMetersPerSecond)
                  .withTargetDirection(scoring ? scoringAngleRotation : feedingAngleRotation)
                  .withTargetRateFeedforward(scoring ? scoringFeedForward : feedingFeedForward));
        }
      } else if (DriverStation.isAutonomousEnabled()
          && (interpolatedTrajectory.hasStep()
              || trajectoryOwner == TrajectoryOwner.FIRST_ENABLED)) {
        setControl(interpolatedTrajectory);
      } else {
        setControl(
            trajectory
                .withVelocityX(speeds.vxMetersPerSecond)
                .withVelocityY(speeds.vyMetersPerSecond)
                .withRotationalRate(speeds.omegaRadiansPerSecond));
      }
    } else {
      if (currentState != SwerveState.TRAJECTORY && interpolatedTrajectory.hasStep()) {
        interpolatedTrajectory.setDirect(new ChassisSpeeds());
      }
      switch (currentState) {
        case TRAJECTORY -> {
          // Same requests autonomous uses: interpolated steps with wheel force feedforwards.
          var speeds = getRequestedSpeeds();
          if (interpolatedTrajectory.hasStep()
              || trajectoryOwner == TrajectoryOwner.FIRST_ENABLED) {
            setControl(interpolatedTrajectory);
          } else {
            setControl(
                trajectory
                    .withVelocityX(speeds.vxMetersPerSecond)
                    .withVelocityY(speeds.vyMetersPerSecond)
                    .withRotationalRate(speeds.omegaRadiansPerSecond));
          }
        }
        case MANUAL -> {
          var speeds = getRequestedSpeeds();
          if (ableToBumpAssist) {
            setControl(
                withFieldRelativeTargetDirection(
                    drivePerspectiveSnaps
                        .withVelocityX(speeds.vxMetersPerSecond)
                        .withVelocityY(speeds.vyMetersPerSecond),
                    SwerveAssist.getRoundedSnapAngle(
                        drivetrainState.Pose.getRotation(), SwerveAssist.BUMP_SNAP_ROUND_ANGLE)));
          } else {
            setControl(
                driverPerspective
                    .withVelocityX(speeds.vxMetersPerSecond)
                    .withVelocityY(speeds.vyMetersPerSecond)
                    .withRotationalRate(speeds.omegaRadiansPerSecond));
          }
        }
        case WARMUP_SCORE, SCORE -> {
          var speeds = getRequestedSpeeds();

          if (ableToXSwerve) {
            DogLog.timestamp("Swerve/XSwerveActive");
            setControl(xRequest);
          } else {
            if (!MathUtil.isNear(0, speeds.omegaRadiansPerSecond, 1e-5)) {
              DogLog.timestamp("Swerve/DriverOverridingRotation");
              setControl(
                  driverPerspective
                      .withVelocityX(speeds.vxMetersPerSecond)
                      .withVelocityY(speeds.vyMetersPerSecond)
                      .withRotationalRate(speeds.omegaRadiansPerSecond));
            } else {
              DogLog.timestamp("Swerve/TryingToAim");
              setControl(
                  withFieldRelativeTargetDirection(
                          drivePerspectiveSnaps
                              .withVelocityX(speeds.vxMetersPerSecond)
                              .withVelocityY(speeds.vyMetersPerSecond),
                          scoringAngleRotation)
                      .withTargetRateFeedforward(scoringFeedForward));
            }
          }
        }
        case WARMUP_FEED, FEED -> {
          var speeds = getRequestedSpeeds();

          if (ableToXSwerve) {
            DogLog.timestamp("Swerve/XSwerveActive");
            setControl(xRequest);
          } else {
            if (!MathUtil.isNear(0, speeds.omegaRadiansPerSecond, 1e-5)) {
              DogLog.timestamp("Swerve/DriverOverridingRotation");
              setControl(
                  driverPerspective
                      .withVelocityX(speeds.vxMetersPerSecond)
                      .withVelocityY(speeds.vyMetersPerSecond)
                      .withRotationalRate(speeds.omegaRadiansPerSecond));
            } else {
              DogLog.timestamp("Swerve/TryingToAim");
              setControl(
                  withFieldRelativeTargetDirection(
                          drivePerspectiveSnaps
                              .withVelocityX(speeds.vxMetersPerSecond)
                              .withVelocityY(speeds.vyMetersPerSecond),
                          feedingAngleRotation)
                      .withTargetRateFeedforward(feedingFeedForward));
            }
          }
        }
      }
    }

    if (DriverStation.isAutonomous() && DriverStation.isDisabled()) {
      var current = drivetrainState.ModuleStates;
      var targets = drivetrainState.ModuleTargets;
      boolean isMisaligned = false;

      for (int i = 0; i < current.length; i++) {
        var actual = current[i];
        var target = targets[i];

        if (MathUtil.isNear(actual.angle.getDegrees(), target.angle.getDegrees(), 10, -180, 180)
            || MathUtil.isNear(
                actual.angle.getDegrees(), target.angle.getDegrees() + 180, 10, -180, 180)) {
          // it's within tolerance
        } else {
          isMisaligned = true;
          break;
        }
      }

      if (isMisaligned) {
        DogLog.logFault("Swerve modules not pointed straight", AlertType.kError);
      } else {
        DogLog.clearFault("Swerve modules not pointed straight");
      }
    } else {
      DogLog.clearFault("Swerve modules not pointed straight");
    }

    DogLog.log("Swerve/ModuleStates", drivetrainState.ModuleStates);
    DogLog.log("Swerve/ModuleTargets", drivetrainState.ModuleTargets);
    DogLog.log("Swerve/RobotRelativeSpeeds", drivetrainState.Speeds);
    DogLog.log("Swerve/FieldRelativeSpeeds", fieldRelativeSpeeds);
    switch (currentState) {
      case WARMUP_SCORE, SCORE -> {
        DogLog.log("Swerve/ScoringAngle", scoringAngle);
        DogLog.log("Swerve/ClampedScoringTolerance", scoringTolerance);
      }
      case WARMUP_FEED, FEED -> {
        DogLog.log("Swerve/FeedingAngle", feedingAngle);
        DogLog.log("Swerve/ClampedFeedingTolerance", feedingTolerance);
      }
      default -> {}
    }
    DogLog.log("Swerve/AbleToBumpAssist", ableToBumpAssist);
    DogLog.log("Swerve/AbleToXSwerve", ableToXSwerve);

    DogLog.log("Swerve/DriverWantsSOTM", driverWantsSotm);
    DogLog.log("Swerve/DriverStillDecidingSotm", driverStillDecidingSotm);
  }

  private double getTargetAngleDegrees() {
    return switch (getState()) {
      case WARMUP_SCORE, SCORE -> scoringAngle;
      case WARMUP_FEED, FEED -> feedingAngle;
      default -> 0.0;
    };
  }

  private double getToleranceDegrees() {
    return switch (getState()) {
      case WARMUP_SCORE, SCORE -> scoringTolerance;
      case WARMUP_FEED, FEED -> useLooseTolerance ? LOOSE_TOLERANCE : feedingTolerance;
      default -> 0.0;
    };
  }

  private void logRequest(SwerveRequest request) {
    var applied = AppliedRequest.DRIVER;
    if (request.equals(xRequest)) {
      applied = AppliedRequest.X_LOCK;
    } else if (request.equals(interpolatedTrajectory)) {
      applied = AppliedRequest.INTERPOLATED_TRAJECTORY;
    } else if (request.equals(trajectory)) {
      applied = AppliedRequest.TRAJECTORY;
    } else if (request.equals(fieldCentricSnaps) || request.equals(drivePerspectiveSnaps)) {
      applied = AppliedRequest.AIM;
    }
    if (applied != loggedRequest) {
      DogLog.log("Swerve/AppliedRequest", applied.name());
      loggedRequest = applied;
    }
    if (trajectoryOwner != loggedTrajectoryOwner) {
      DogLog.log("Swerve/TrajectoryOwner", trajectoryOwner.name());
      loggedTrajectoryOwner = trajectoryOwner;
    }
  }

  private void setControl(SwerveRequest request) {
    lastAppliedRequest = request;
    logRequest(request);
    drivetrain.setControl(request);
  }

  private void setFeedingAngle(double angleDegrees) {
    if (feedingAngle != angleDegrees) {
      feedingAngle = angleDegrees;
      feedingAngleRotation = Rotation2d.fromDegrees(angleDegrees);
    }
  }

  private void setScoringAngle(double angleDegrees) {
    if (scoringAngle != angleDegrees) {
      scoringAngle = angleDegrees;
      scoringAngleRotation = Rotation2d.fromDegrees(angleDegrees);
    }
  }

  private void startSimThread() {
    lastSimTime = Utils.getCurrentTimeSeconds();

    /* Run simulation at a faster rate so PID gains behave more reasonably */
    simNotifier =
        new Notifier(() -> {
          double currentTime = Utils.getCurrentTimeSeconds();
          double deltaTime = currentTime - lastSimTime;
          lastSimTime = currentTime;

          /* use the measured time delta, get battery voltage from WPILib */
          drivetrain.updateSimState(deltaTime, RobotController.getBatteryVoltage());
        });
    simNotifier.startPeriodic(SIM_LOOP_PERIOD);
  }

  private SwerveRequest.FieldCentricFacingAngle withFieldRelativeTargetDirection(
      SwerveRequest.FieldCentricFacingAngle request, Rotation2d targetDirection) {
    if (request.ForwardPerspective == ForwardPerspectiveValue.OperatorPerspective) {
      var snapSetpoint =
          FmsUtil.isRedAlliance()
              ? targetDirection.plus(drivetrain.getOperatorForwardDirection())
              : targetDirection;

      return request.withTargetDirection(snapSetpoint);
    }

    return request.withTargetDirection(targetDirection);
  }

  @Override
  protected void collectInputs() {
    drivetrainState = drivetrain.getState();
    robotRelativeSpeeds = drivetrainState.Speeds;
    // Phoenix stamps its state with the same clock Trailblazer runs on.
    moduleSnapshot =
        ModuleSnapshot.of(
            drivetrainState.Timestamp, drivetrainState.ModuleStates, drivetrainState.Speeds);
    fieldRelativeSpeeds =
        ChassisSpeeds.fromRobotRelativeSpeeds(
            robotRelativeSpeeds, drivetrainState.Pose.getRotation());

    ableToXSwerve =
        switch (getState()) {
          case SCORE -> {
            yield X_SWERVE_DEBOUNCER.calculate(
                MathUtil.isNear(
                        Math.toDegrees(MathUtil.angleModulus(Math.toRadians(scoringAngle))),
                        drivetrainState.Pose.getRotation().getDegrees(),
                        scoringTolerance,
                        -180.0,
                        180.0)
                    && MathHelpers.getLinearVelocity(getRequestedSpeeds()) < 1e-5);
          }
          case FEED -> {
            yield X_SWERVE_DEBOUNCER.calculate(
                MathUtil.isNear(
                        Math.toDegrees(MathUtil.angleModulus(Math.toRadians(feedingAngle))),
                        drivetrainState.Pose.getRotation().getDegrees(),
                        feedingTolerance,
                        -180.0,
                        180.0)
                    && MathHelpers.getLinearVelocity(getRequestedSpeeds()) < 1e-5);
          }
          default -> false;
        };

    ableToBumpAssist =
        DSOptions.USE_BUMP_ASSIST.get()
            && !DriverStation.isAutonomousEnabled()
            && health.isLocalizationHealthy()
            && SwerveAssist.ableToBumpAssist(drivetrainState.Pose, fieldRelativeSpeeds);

    var requestedSpeeds = getRequestedSpeeds();
    var movingInScoreOrFeed =
        MathHelpers.getLinearVelocity(requestedSpeeds) > 1e-6
            && (getState() == SwerveState.SCORE || getState() == SwerveState.FEED);
    var usingTeleopDrive = !DriverStation.isAutonomousEnabled();
    var sotmDelayElapsed = timeout(DRIVER_WANTS_SOTM_DELAY.get());
    driverWantsSotm = (sotmDelayElapsed && movingInScoreOrFeed) || !usingTeleopDrive;
    driverStillDecidingSotm = !sotmDelayElapsed && movingInScoreOrFeed && usingTeleopDrive;

    switch (getState()) {
      case SCORE -> {
        currentMaxAngularRate =
            maxAngularVelocityRateLimiter.calculate(MAX_ANGULAR_RATE_SHOOTING.get());
        currentMaxLinearRate =
            maxLinearVelocityRateLimiter.calculate(MAX_LINEAR_RATE_SCORING.get());
      }
      case FEED -> {
        currentMaxAngularRate =
            maxAngularVelocityRateLimiter.calculate(MAX_ANGULAR_RATE_SHOOTING.get());
        currentMaxLinearRate =
            maxLinearVelocityRateLimiter.calculate(MAX_LINEAR_RATE_FEEDING.get());
      }
      default -> {
        currentMaxAngularRate =
            maxAngularVelocityRateLimiter.calculate(Units.radiansToRotations(MAX_ANGULAR_RATE));
        currentMaxLinearRate = maxLinearVelocityRateLimiter.calculate(MAX_LINEAR_RATE);
      }
    }

    currentMaxAngularRateRotation = Rotation2d.fromRotations(currentMaxAngularRate);
    teleopDriveSource.setMaxVelocity(currentMaxLinearRate, currentMaxAngularRateRotation);

    double maxAngularRateRadPerSec = Units.rotationsToRadians(currentMaxAngularRate);
    drivePerspectiveSnaps.withMaxAbsRotationalRate(maxAngularRateRadPerSec);
    fieldCentricSnaps.withMaxAbsRotationalRate(maxAngularRateRadPerSec);

    Optional<Rotation2d> targetRotation = Optional.empty();
    switch (getState()) {
      case WARMUP_SCORE, SCORE -> targetRotation = Optional.of(scoringAngleRotation);
      case WARMUP_FEED, FEED -> targetRotation = Optional.of(feedingAngleRotation);
      case MANUAL -> {
        if (ableToBumpAssist) {
          targetRotation =
              Optional.of(
                  SwerveAssist.getRoundedSnapAngle(
                      drivetrainState.Pose.getRotation(), SwerveAssist.BUMP_SNAP_ROUND_ANGLE));
        }
      }
      default -> {}
    }

    Optional<Translation2d> closestObstacle =
        FieldUtil.SNAPPING_OBSTACLES.closestPoint(drivetrainState.Pose.getTranslation());
    Translation2d centerOfRotation = Translation2d.kZero;
    if (FeatureFlags.DYNAMIC_CENTER_OF_ROTATION.getAsBoolean()
        && closestObstacle.isPresent()
        && targetRotation.isPresent()) {
      if (drivetrainState.Pose.getTranslation().getDistance(closestObstacle.orElseThrow())
          <= Units.feetToMeters(1.0) + 0.4) {
        if (MathUtil.isNear(
            0,
            drivetrainState.Pose.getRotation().minus(targetRotation.orElseThrow()).getDegrees(),
            DYNAMIC_CENTER_OF_ROTATION_TRIGGER_TOLERANCE_DEGREES)) {
          centerOfRotation =
              closestObstacle
                  .orElseThrow()
                  .minus(drivetrainState.Pose.getTranslation())
                  .rotateBy(drivetrainState.Pose.getRotation().unaryMinus());
        }
      }
    }
    drivePerspectiveSnaps.withCenterOfRotation(centerOfRotation);
    fieldCentricSnaps.withCenterOfRotation(centerOfRotation);
  }
}
