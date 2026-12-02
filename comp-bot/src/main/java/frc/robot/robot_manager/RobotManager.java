package frc.robot.robot_manager;

import static edu.wpi.first.units.Units.Meters;

import com.team581.math.MathHelpers;
import com.team581.swerve.SwerveAssist;
import com.team581.util.FeedLocation;
import com.team581.util.FieldUtil;
import com.team581.util.state_machines.StateMachineSubsystem;
import dev.doglog.DogLog;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.networktables.DoubleSubscriber;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.XboxController;
import frc.robot.Hardware;
import frc.robot.config.DSOptions;
import frc.robot.config.FeatureFlags;
import frc.robot.health.HealthManager;
import frc.robot.hub_activity.HubActivity;
import frc.robot.localization.Localization;
import frc.robot.power_manager.PowerManager;
import frc.robot.robot_manager.hopper_manager.HopperManager;
import frc.robot.shooter.Shooter;
import frc.robot.shooter.ShooterConfig;
import frc.robot.shooter.ShooterGoalStatus;
import frc.robot.shooter_hood.ShooterHood;
import frc.robot.shooter_hood.ShooterHoodGoalStatus;
import frc.robot.swerve.Swerve;
import frc.robot.swerve.SwerveGoalStatus;
import frc.robot.util.AimParameterUtil;
import frc.robot.util.AimParameterUtil.AimingParameters;
import frc.robot.util.scheduling.SubsystemPriority;
import frc.robot.vision.Vision;

public class RobotManager extends StateMachineSubsystem<RobotState> {
  private static final double PRESET_FEED_DISTANCE = 0.0;
  public final HopperManager hopperManager;
  public final Localization localization;
  public final Swerve swerve;
  public final Hardware hardware;
  private final ShooterHood shooterHood;
  public final Shooter shooter;
  private final Vision vision;
  public final XboxController driverController;
  private final HealthManager health;
  private final HubActivity hubActivity;

  public final PowerManager powerManager;
  private Pose2d robotPose = Pose2d.kZero;

  private boolean nearTrench = false;
  private AimingParameters scoringParameters = new AimingParameters(0, 0, 0, 0);
  private AimingParameters feedingParameters = new AimingParameters(0, 0, 0, 0);

  private AimingParameters fallbackFeedingParameters = new AimingParameters(0, 0, 0, 0);
  private boolean isMoving = false;
  private boolean trenchOverride = false;

  private boolean isInAllianceZone = false;
  private boolean isInSafeFeedingLocation = true;

  // Separates close scoring (about 2.38 m) from next-to-trench scoring (about 2.90 m).
  private DoubleSubscriber SLOW_SCORING_DISTANCE_THRESHOLD =
      DogLog.tunable("RobotManager/FarScoreThreshold", 3.0, Meters);

  private DoubleSubscriber SLOW_FEEDING_DISTANCE_THRESHOLD =
      DogLog.tunable("RobotManager/FarFeedThreshold", 8.5, Meters);

  private FeedLocation feedLocation = FeedLocation.RIGHT;

  public RobotManager(
      HopperManager hopperManager,
      ShooterHood shooterHood,
      Localization localization,
      Swerve swerve,
      Shooter shooter,
      Vision vision,
      XboxController driverController,
      HealthManager health,
      HubActivity hubActivity,
      Hardware hardware,
      PowerManager powerManager) {
    super(SubsystemPriority.ROBOT_MANAGER, RobotState.IDLE);
    this.hopperManager = hopperManager;
    this.shooterHood = shooterHood;
    this.localization = localization;
    this.swerve = swerve;
    this.shooter = shooter;
    this.vision = vision;
    this.driverController = driverController;
    this.health = health;
    this.hubActivity = hubActivity;
    this.hardware = hardware;
    this.powerManager = powerManager;
  }

  /** Starts hold-to-align; only honored while teleop-enabled. */
  public void autoAlignRequest() {
    if (DriverStation.isTeleopEnabled()) {
      setStateFromRequest(RobotState.AUTO_ALIGN);
    }
  }

  /** Ends hold-to-align and returns to normal driver control. */
  public void cancelAutoAlignRequest() {
    if (getState() == RobotState.AUTO_ALIGN) {
      idleRequest();
    }
  }

  public void cancelIntakeRequest() {
    hopperManager.setDriverWantsIntake(false);
  }

  public void cancelStowDeployRequest() {
    hopperManager.setOperatorWantsStow(false);
  }

  public void cancelWarmupRequest() {
    switch (getState()) {
      case SCORE,
          PREPARE_SCORE,
          PREPARE_FALLBACK_SCORE,
          FALLBACK_SCORE,
          FEED,
          PREPARE_FEED,
          PREPARE_FALLBACK_FEED,
          FALLBACK_FEED -> {}
      default -> {
        idleRequest();
      }
    }
  }

  public void forceShootRequest() {
    if (getState() != RobotState.FORCE_SCORE) {
      setStateFromRequest(RobotState.PREPARE_FORCE_SCORE);
    }
  }

  public void homeDeployInAutoRequest() {
    hopperManager.deploy.homeInAutoRequest();
  }

  public void homeDeployRequest() {
    hopperManager.deploy.homingRequest();
  }

  public void homeShooterHoodRequest() {
    shooterHood.homingRequest();
  }

  public void idleRequest() {
    setStateFromRequest(RobotState.IDLE);
  }

  public void intakeAutoRequest() {
    hopperManager.setDriverWantsIntake(true);
  }

  /** Whether the mechanism auto align waits on (the hood demo move) has arrived. */
  public boolean isAutoAlignMechanismReady() {
    return shooterHood.isAlignDemoReady();
  }

  public void prepareFeedRequest() {
    if (getState() != RobotState.FALLBACK_FEED && getState() != RobotState.FEED) {
      if (!health.isLocalizationHealthy()) {
        setStateFromRequest(RobotState.PREPARE_FALLBACK_FEED);
      } else {
        setStateFromRequest(RobotState.PREPARE_FEED);
      }
    }
  }

  public void prepareScoreOrFeedRequest() {
    if (FeatureFlags.BRING_UP.getAsBoolean()) {
      forceShootRequest();
      return;
    }
    if (isInAllianceZone) {
      prepareScoreRequest();
    } else {
      prepareFeedRequest();
    }
  }

  public void prepareScoreRequest() {
    if (getState() != RobotState.FALLBACK_SCORE && getState() != RobotState.SCORE) {
      if (!health.isLocalizationHealthy()) {
        setStateFromRequest(RobotState.PREPARE_FALLBACK_SCORE);
      } else {
        setStateFromRequest(RobotState.PREPARE_SCORE);
      }
    }
  }

  public void setTrenchOverrideRequest(boolean trenchOverride) {
    this.trenchOverride = trenchOverride;
  }

  public void stowDeployRequest() {
    hopperManager.setOperatorWantsStow(true);
  }

  @Override
  public void teleopInit() {
    super.teleopInit();
    idleRequest();
  }

  public void unjamRequest() {
    setStateFromRequest(RobotState.UNJAM);
  }

  public void warmupFeedRequest() {
    switch (getState()) {
      case FEED, PREPARE_FEED, PREPARE_FALLBACK_FEED, FALLBACK_FEED -> {}
      default -> {
        setStateFromRequest(RobotState.WARMUP_FEED);
      }
    }
  }

  public void warmupScoreOrFeedRequest() {
    if (isInAllianceZone) {
      warmupScoreRequest();
    } else {
      warmupFeedRequest();
    }
  }

  public void warmupScoreRequest() {
    switch (getState()) {
      case SCORE, PREPARE_SCORE, PREPARE_FALLBACK_SCORE, FALLBACK_SCORE -> {}
      default -> {
        setStateFromRequest(RobotState.WARMUP_SCORE);
      }
    }
  }

  private void logFeedTransition() {
    DogLog.log("RobotManager/Feeding/FeedTransition/NotInAllianceZone", !isInAllianceZone);
    DogLog.log(
        "RobotManager/Feeding/FeedTransition/SwerveLookaheadGoalStatus",
        swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get()));
    DogLog.log(
        "RobotManager/Feeding/FeedTransition/ShooterGoalStatus", shooter.getGoalStatusDebounced());
    DogLog.log("RobotManager/Feeding/FeedTransition/SafeFeedLocation", isInSafeFeedingLocation);
    DogLog.log(
        "RobotManager/Feeding/FeedTransition/ShooterHoodGoalStatus", shooterHood.getGoalStatus());
    DogLog.log(
        "RobotManager/Feeding/FeedTransition/LocalizationHealthy", health.isLocalizationHealthy());
    DogLog.log("RobotManager/Feeding/ScoreTransition/NotNearTrench", !nearTrench);
    DogLog.log("RobotManager/Feeding/FeedTransition/IsMoving", isMoving);
  }

  private void logScoringTransition() {
    DogLog.log("RobotManager/Scoring/ScoreTransition/InAllianceZone", isInAllianceZone);
    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/SwerveLookaheadGoalStatus",
        swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get()));
    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/ShooterGoalStatus", shooter.getGoalStatusDebounced());
    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/ShooterHoodGoalStatus", shooterHood.getGoalStatus());
    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/LocalizationTrustworthy",
        localization.isTrustworthy());

    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/HubActive", hubActivity.getTOFBasedHubActive());
    DogLog.log("RobotManager/Scoring/ScoreTransition/NotNearTrench", !nearTrench);
    DogLog.log(
        "RobotManager/Scoring/ScoreTransition/SwerveSafeSpeed", !swerve.isMovingBeyondSafeSpeed());
  }

  private void smartFeedingPowerManagerRequest() {
    if (robotPose.getTranslation().getDistance(feedLocation.getTranslation())
        > SLOW_FEEDING_DISTANCE_THRESHOLD.get()) {
      powerManager.feedingFarRequest();
    } else {
      powerManager.feedingRequest();
    }
  }

  private void smartHoodPrepareScoreRequest() {
    // If cameras are offline or we are near a trench, always be idle
    if (!health.isLocalizationHealthy() || nearTrench) {
      shooterHood.idleRequest();
      DogLog.log("RobotManager/Scoring/SmartPrepareScore/HoodStatus", "NearTrench");
    } else {
      DogLog.log("RobotManager/Scoring/SmartPrepareScore/HoodStatus", "NotNearTrench");

      shooterHood.scoreRequest(scoringParameters.distance());
    }
  }

  private void smartScoringPowerManagerRequest() {
    if (hubActivity.shouldBeastMode()) {
      powerManager.beastModeRequest();
    } else if (robotPose.getTranslation().getDistance(FieldUtil.HUB_POSE.getTranslation())
        > SLOW_SCORING_DISTANCE_THRESHOLD.get()) {
      powerManager.scoringFarRequest();
    } else {
      powerManager.scoringRequest();
    }
  }

  @Override
  protected void afterTransition(RobotState newState) {
    switch (newState) {
      case IDLE -> {
        // hoppermanager controlled separately
        vision.hubTagsRequest();
        shooter.idleRequest();
        shooterHood.idleRequest();
        swerve.normalDriveRequest();
        powerManager.idleRequest();
      }
      case PREPARE_FORCE_SCORE -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.prepareScoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.normalDriveRequest();
        powerManager.scoringRequest();
      }
      case FORCE_SCORE -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.normalDriveRequest();
        powerManager.scoringRequest();
      }
      case PREPARE_FEED -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.prepareFeedRequest(feedingParameters.distance());
        shooterHood.feedRequest(feedingParameters.distance());
        swerve.feedRequest(feedingParameters);
        smartFeedingPowerManagerRequest();
      }
      case FEED -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.feedRequest(feedingParameters.distance());
        shooterHood.feedRequest(feedingParameters.distance());
        swerve.feedRequest(feedingParameters);
        smartFeedingPowerManagerRequest();
      }
      case PREPARE_SCORE -> {
        // hoppermanager controlled separately
        vision.hubTagsRequest();
        shooter.prepareScoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        smartScoringPowerManagerRequest();
      }
      case SCORE -> {
        // hoppermanager controlled separately
        vision.hubTagsRequest();
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        smartScoringPowerManagerRequest();
      }
      case PREPARE_FALLBACK_FEED -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.prepareFeedRequest(PRESET_FEED_DISTANCE);
        shooterHood.feedRequest(PRESET_FEED_DISTANCE);
        swerve.feedRequest(fallbackFeedingParameters);
        powerManager.feedingRequest();
      }
      case FALLBACK_FEED -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.feedRequest(PRESET_FEED_DISTANCE);
        shooterHood.feedRequest(PRESET_FEED_DISTANCE);
        swerve.feedRequest(fallbackFeedingParameters);
        smartFeedingPowerManagerRequest();
      }
      case PREPARE_FALLBACK_SCORE -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.prepareScoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        powerManager.scoringRequest();
      }
      case FALLBACK_SCORE -> {
        // hoppermanager controlled separately
        vision.tagsRequest();
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        powerManager.scoringRequest();
      }
      case UNJAM -> {
        hopperManager.unjamRequest();
        vision.tagsRequest();
        shooter.scoreRequest(3);
        shooterHood.scoreRequest(3);
        swerve.normalDriveRequest();
        powerManager.idleRequest();
      }
      case WARMUP_SCORE -> {
        vision.hubTagsRequest();
        shooter.prepareScoreRequest(scoringParameters.distance());
        shooterHood.idleRequest();
        swerve.warmupScoreRequest(scoringParameters);
        powerManager.scoringRequest();
        hopperManager.idleRequest();
      }
      case WARMUP_FEED -> {
        vision.tagsRequest();
        shooter.prepareFeedRequest(feedingParameters.distance());
        shooterHood.idleRequest();
        swerve.warmupFeedRequest(feedingParameters);
        smartFeedingPowerManagerRequest();
        hopperManager.idleRequest();
      }
      case AUTO_ALIGN -> {
        vision.tagsRequest();
        shooter.idleRequest();
        shooterHood.alignDemoRequest();
        swerve.trajectoryRequest();
        powerManager.idleRequest();
        hopperManager.idleRequest();
      }
    }
  }

  @Override
  protected void collectInputs() {
    hubActivity.updateShooterScoringTOF(shooter.getScoreTimeOfFlight(scoringParameters.distance()));

    robotPose = localization.getPose();
    feedLocation = FeedLocation.closest(robotPose);
    double robotRotation = robotPose.getRotation().getDegrees();
    vision.setEstimatedPoseAngle(robotRotation);
    var speeds = swerve.getFieldRelativeSpeeds();
    var velocity = MathHelpers.getLinearVelocity(speeds);
    vision.setRobotVelocity(velocity);

    isMoving = velocity > 0.2;

    nearTrench =
        !trenchOverride
            && (FieldUtil.inTrench(robotPose.getTranslation())
                || SwerveAssist.ableToTrenchAssist(robotPose, speeds));

    Pose2d robotPoseUsedForScoring =
        health.isLocalizationHealthy()
            ? robotPose
            : new Pose2d(
                FieldUtil.getFallbackScorePoint().getTranslation(), robotPose.getRotation());
    scoringParameters =
        getState() == RobotState.WARMUP_SCORE || !swerve.driverWantsSotm()
            ? AimParameterUtil.getStaticScoringParameters(robotPoseUsedForScoring, speeds)
            : AimParameterUtil.getScoringParameters(robotPoseUsedForScoring, speeds);

    boolean needFeedingParams =
        !DriverStation.isAutonomous()
            || getState() == RobotState.PREPARE_FEED
            || getState() == RobotState.FEED
            || getState() == RobotState.WARMUP_FEED;
    if (needFeedingParams) {
      feedingParameters =
          getState() == RobotState.WARMUP_FEED || !swerve.driverWantsSotm()
              ? AimParameterUtil.getStaticFeedingParameters(feedLocation, robotPose, speeds)
              : AimParameterUtil.getFeedingParameters(feedLocation, robotPose, speeds);
    }

    if (getState() == RobotState.PREPARE_FALLBACK_FEED
        || getState() == RobotState.FALLBACK_FEED
        || !DriverStation.isAutonomous()) {
      fallbackFeedingParameters =
          AimParameterUtil.getFallbackFeedingParameters(robotPose.getRotation());
    }
    isInAllianceZone =
        !health.isLocalizationHealthy()
            ? hubActivity.getTOFBasedHubActive()
            : FieldUtil.isRobotPastObstacleTowardAllianceZone(robotPose.getTranslation());

    isInSafeFeedingLocation =
        !health.isLocalizationHealthy()
            || !FieldUtil.isFeedPathObstructed(
                robotPose.getTranslation(), feedLocation.getTranslation());

    shooter.updateHopperState(
        hopperManager.feeder.getAverageCurrent(), hopperManager.hasBallsInTower());
    DogLog.log("RobotManager/Feeding/IsInSafeFeedingLocation", isInSafeFeedingLocation);
  }

  @Override
  protected RobotState getNextState(RobotState currentState) {
    return switch (currentState) {
      // No auto transitions for these states
      case UNJAM, FORCE_SCORE, WARMUP_FEED, WARMUP_SCORE, IDLE -> currentState;
      case AUTO_ALIGN -> DriverStation.isTeleopEnabled() ? currentState : RobotState.IDLE;
      case PREPARE_FORCE_SCORE -> {
        if (shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
            && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY) {
          yield RobotState.FORCE_SCORE;
        }
        yield currentState;
      }
      case PREPARE_FALLBACK_SCORE, FALLBACK_SCORE -> {
        // In pit functionality, we don't care about anything other than raw mechanism
        // states
        if (DSOptions.PIT_FUNCTIONALITY.getAsBoolean()) {
          yield shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
                  && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
              ? RobotState.FALLBACK_SCORE
              : RobotState.PREPARE_FALLBACK_SCORE;
        }

        yield !isMoving
                && (swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                        == SwerveGoalStatus.READY
                    && shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
                    && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY)
            ? RobotState.FALLBACK_SCORE
            : RobotState.PREPARE_FALLBACK_SCORE;
      }
      case PREPARE_FALLBACK_FEED, FALLBACK_FEED ->
          swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                      == SwerveGoalStatus.READY
                  && shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
                  && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
              ? RobotState.FALLBACK_FEED
              : RobotState.PREPARE_FALLBACK_FEED;
      case PREPARE_SCORE -> {
        logScoringTransition();

        if (!isInAllianceZone) {
          if (DriverStation.isTeleop()) {
            yield RobotState.PREPARE_FEED;
          }
          yield currentState;
        }

        if (swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                == SwerveGoalStatus.READY
            && !swerve.isMovingBeyondSafeSpeed()
            && !swerve.driverStillDecidingSotm()
            && localization.imu.accelerationLowEnoughToShoot()
            && shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
            && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
            && localization.isTrustworthy()
            && hubActivity.getTOFBasedHubActive()
            && !nearTrench) {
          yield RobotState.SCORE;
        }
        yield currentState;
      }
      case SCORE -> {
        logScoringTransition();

        if (!isInAllianceZone) {
          if (DriverStation.isTeleop()) {
            yield RobotState.PREPARE_FEED;
          }
          yield currentState;
        }

        if ((!FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean()
                || (swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                        == SwerveGoalStatus.READY
                    && !swerve.isMovingBeyondSafeSpeed()
                    && !swerve.driverStillDecidingSotm()
                    && localization.imu.accelerationLowEnoughToShoot()
                    && shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
                    && localization.isTrustworthy()
                    && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
                    && hubActivity.getTOFBasedHubActive()))
            && !nearTrench) {
          yield currentState;
        }

        yield RobotState.PREPARE_SCORE;
      }
      case PREPARE_FEED -> {
        logFeedTransition();

        if (isInAllianceZone) {
          yield RobotState.PREPARE_SCORE;
        }

        if (swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                == SwerveGoalStatus.READY
            && !swerve.isMovingBeyondSafeSpeed()
            && shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
            && isInSafeFeedingLocation
            && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
            && health.isLocalizationHealthy()) {

          yield RobotState.FEED;
        } else {
          yield currentState;
        }
      }
      case FEED -> {
        if (isInAllianceZone) {
          yield RobotState.PREPARE_SCORE;
        }

        logFeedTransition();
        if (!FeatureFlags.CANCEL_IN_PROGRESS_SHOT.getAsBoolean()
            || (shooter.getGoalStatusDebounced() == ShooterGoalStatus.READY
                && !swerve.isMovingBeyondSafeSpeed()
                && isInSafeFeedingLocation
                && swerve.getGoalStatus(ShooterConfig.FEEDER_TO_SHOOTER_TRAVEL_TIME.get())
                    == SwerveGoalStatus.READY
                && shooterHood.getGoalStatus() == ShooterHoodGoalStatus.READY
                && health.isLocalizationHealthy())) {

          yield currentState;
        } else {

          yield RobotState.PREPARE_FEED;
        }
      }
      default -> currentState;
    };
  }

  @Override
  protected void whileInState(RobotState state) {
    switch (state) {
      case IDLE -> {
        shooterHood.idleRequest();
        swerve.normalDriveRequest();
        hopperManager.idleRequest();
      }

      case PREPARE_SCORE -> {
        shooter.prepareScoreRequest(scoringParameters.distance());
        smartHoodPrepareScoreRequest();
        swerve.scoreRequest(scoringParameters);
        smartScoringPowerManagerRequest();
        hopperManager.idleRequest();
        // isHubActive always logged
      }
      case SCORE -> {
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        hopperManager.scoreRequest(hubActivity.shouldBeastMode());
        smartScoringPowerManagerRequest();
      }
      case FORCE_SCORE -> {
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        hopperManager.scoreRequest(hubActivity.shouldBeastMode());
      }
      case PREPARE_FEED -> {
        shooter.prepareFeedRequest(feedingParameters.distance());
        shooterHood.feedRequest(feedingParameters.distance());
        swerve.feedRequest(feedingParameters);
        hopperManager.idleRequest();
        smartFeedingPowerManagerRequest();
      }
      case FEED -> {
        shooter.feedRequest(feedingParameters.distance());
        shooterHood.feedRequest(feedingParameters.distance());
        swerve.feedRequest(feedingParameters);
        hopperManager.feedRequest();
        smartFeedingPowerManagerRequest();
      }

      // Fallback states
      case PREPARE_FALLBACK_SCORE -> {
        // Automatically update scoring parameters with preset pose
        shooter.prepareScoreRequest(scoringParameters.distance());
        if (isMoving) {
          shooterHood.idleRequest();
        } else {
          shooterHood.scoreRequest(scoringParameters.distance());
        }
        swerve.feedRequest(scoringParameters);
      }
      case FALLBACK_SCORE -> {
        // Automatically update scoring parameters with preset pose
        shooter.scoreRequest(scoringParameters.distance());
        shooterHood.scoreRequest(scoringParameters.distance());
        swerve.scoreRequest(scoringParameters);
        hopperManager.scoreRequest(hubActivity.shouldBeastMode());
      }
      case PREPARE_FALLBACK_FEED -> {
        swerve.feedRequest(fallbackFeedingParameters);
        smartFeedingPowerManagerRequest();
      }
      case FALLBACK_FEED -> {
        swerve.feedRequest(fallbackFeedingParameters);
        hopperManager.feedRequest();
        smartFeedingPowerManagerRequest();
      }
      case WARMUP_SCORE -> {
        shooter.prepareScoreRequest(scoringParameters.distance());
        shooterHood.idleRequest();
        swerve.warmupScoreRequest(scoringParameters);
        hopperManager.idleRequest();
      }
      case WARMUP_FEED -> {
        shooter.prepareFeedRequest(feedingParameters.distance());
        shooterHood.idleRequest();
        swerve.warmupFeedRequest(feedingParameters);
        hopperManager.idleRequest();
        smartFeedingPowerManagerRequest();
      }
      case AUTO_ALIGN -> {
        shooterHood.alignDemoRequest();
        swerve.trajectoryRequest();
        hopperManager.idleRequest();
      }
      default -> {}
    }

    swerve.setUseLooseTolerance(getState().isFeeding() && timeout(1.0));

    DogLog.log("RobotManager/Feeding/FeedLocation", feedLocation);
    DogLog.log("RobotManager/Feeding/FeedParameters", feedingParameters);
    DogLog.log("RobotManager/Scoring/ScoringParameters", scoringParameters);
    MechanismVisualizer.log(robotPose, shooterHood.getAngle(), hopperManager.deploy.getPosition());
  }
}
