package frc.robot.vision.limelight;

import com.team581.config.CameraConfig;
import com.team581.mechanisms.vision.CameraHealth;
import com.team581.util.state_machines.StateMachineSubsystem;
import com.team581.vision.limelight.LimelightHelpers;
import com.team581.vision.limelight.LimelightHelpers.PoseEstimate;
import com.team581.vision.limelight.PoseEstimateValidator;
import com.team581.vision.results.OptionalTagResult;
import edu.wpi.first.wpilibj.DriverStation;
import edu.wpi.first.wpilibj.Timer;
import frc.robot.util.scheduling.SubsystemPriority;

public class Limelight extends StateMachineSubsystem<LimelightState> {
  public final String limelightTableName;
  private final String mtTimestampKey;
  public final CameraConfig config;
  private final String rawPoseKey;
  private double angularVelocity = 0.0; // As robot moves
  private double linearVelocity = 0.0; // As robot moves
  private OptionalTagResult tagResult = new OptionalTagResult();
  private final String name;
  private final PoseEstimateValidator poseEstimateValidator;
  private final Timer limelightTimer = new Timer();
  // TODO: Update from the Limelight heartbeat (see comp-bot's updateHealth()).
  private CameraHealth cameraHealth = CameraHealth.NO_TARGETS;
  private boolean updatedLimelightPos = false; // false or true dependant;

  private boolean latestEstimateTrusted = false; // false or true dependent;
  private PoseEstimate latestEstimate = new PoseEstimate();

  public Limelight(String name, LimelightState initialState, CameraConfig config) {
    super(SubsystemPriority.VISION, initialState);
    this.name = name;
    this.config = config;
    limelightTableName = "limelight-" + name;
    mtTimestampKey = "Vision/" + name + "/Tags/MTTimestamp";
    rawPoseKey = "Vision/" + name + "/Tags/RawLimelightPose";
    poseEstimateValidator = new PoseEstimateValidator(name);
    limelightTimer.start();
  }

  public CameraHealth getCameraHealth() {
    return cameraHealth;
  }

  public OptionalTagResult getTagResult() {
    return tagResult;
  }

  public boolean isOnlineForTags() {
    return switch (getState()) {
      case TAGS, HUB_TAGS, OFF -> getCameraHealth() != CameraHealth.OFFLINE;
      default -> false;
    };
  }

  @Override
  public void robotPeriodic() {
    latestEstimate = LimelightHelpers.getBotPoseEstimate_wpiBlue(limelightTableName);
    super.robotPeriodic();

    if (DriverStation.isDisabled()) {
      if (!updatedLimelightPos && getCameraHealth() != CameraHealth.OFFLINE) {
        LimelightHelpers.setCameraPose_RobotSpace(
            limelightTableName,
            config.forward(),
            config.right(),
            config.up(),
            config.roll(),
            config.pitch(),
            config.yaw());

        updatedLimelightPos = true;
      }
    }
  }

  // planning to add fiducial aka apriltags data according to Jonah! * REMEMBER THIS!!

  /** Whether the latest trusted estimate saw a Hub tag. */
  public boolean seeingHubTag() {
    // TODO: Check latestEstimate.rawFiducials against the active Hub tags once
    // latestEstimateTrusted is set by the pose estimate validation.
    return false;
  }

  public void sendImuData(
      double robotHeading,
      double angularVelocity,
      double pitch,
      double pitchRate,
      double roll,
      double rollRate) {
    LimelightHelpers.SetRobotOrientation(
        limelightTableName, robotHeading, 0.0, pitch, pitchRate, roll, rollRate);
    this.angularVelocity = angularVelocity;
  }

  public void setRobotVelocity(double velocity) {
    this.linearVelocity = velocity;
  }

  // add autonomuos too early but something to keep in mind!

  public void setState(LimelightState state) {
    setStateFromRequest(state);
  }
}
