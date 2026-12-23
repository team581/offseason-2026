package frc.robot.config;

import com.team581.trailblazer3.field.Field2026;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.FieldGeometry;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.wpilibj.DriverStation.Alliance;

public final class CompAutoField {
  public static final FieldGeometry FIELD = Field2026.FIELD_2026;

  public static final Pose2d RIGHT_TRENCH_START =
      new Pose2d(FieldUtil.BLUE_OUTPOST_TRENCH_CENTER.getTranslation(), Rotation2d.k180deg);
  public static final Pose2d RIGHT_TRENCH_ALIGNTARGET =
      new Pose2d(
          FieldUtil.BLUE_OUTPOST_TRENCH_CENTER.getTranslation().minus(new Translation2d(0.5, 0.0)),
          Rotation2d.k180deg);

  public static final Pose2d RIGHT_TRENCH_EXIT = offset(RIGHT_TRENCH_START, -3.0, 0.0);

  /** In front of the Hub, facing it. The rear shooter aligns facing the other way. */
  public static final Pose2d HUB_FRONT_SHOT =
      pose(
          FieldUtil.BLUE_HUB_TRANSLATION.getX() - FieldUtil.HUB_RADIUS_METERS - 0.55,
          FieldUtil.BLUE_HUB_TRANSLATION.getY(),
          0.0);

  /** Not used yet: there is no auto align target for the climb tower. */
  public static final Pose2d RIGHT_CLIMB_POSE =
      pose(
          FieldUtil.FIELD_LENGTH_X - Units.inchesToMeters(608.375814) + 0.6,
          FieldUtil.FIELD_WIDTH_Y - Units.inchesToMeters(193.71875) + 0.25,
          180.0);

  public static final Pose2d LEFT_TRENCH_START =
      new Pose2d(
          RIGHT_TRENCH_START.getX(),
          FIELD.widthMeters() - RIGHT_TRENCH_START.getY(),
          Rotation2d.k180deg);

  /** Field keepouts for the comp bot's 35" bumpers, Blue side. */
  public static final FieldClearance CLEARANCE =
      Field2026.clearance(Units.inchesToMeters(35.0 / 2));

  /** Converts red-side coordinates in meters and degrees to the blue authoring frame. */
  public static Pose2d fromRed(double xMeters, double yMeters, double headingDegrees) {
    return FIELD.flipPose(pose(xMeters, yMeters, headingDegrees));
  }

  public static Pose2d offset(Pose2d base, double dxMeters, double dyMeters) {
    return new Pose2d(base.getX() + dxMeters, base.getY() + dyMeters, base.getRotation());
  }

  public static Pose2d pose(double xMeters, double yMeters, double headingDegrees) {
    return new Pose2d(xMeters, yMeters, Rotation2d.fromDegrees(headingDegrees));
  }

  public static Pose2d pose(Pose2d blue, Alliance alliance) {
    return alliance == Alliance.Blue ? blue : FIELD.flipPose(blue);
  }

  /**
   * The field heading in degrees that points the rear shooter at the Blue Hub from {@code blue}, a
   * Blue-side point. Use it as a segment's static heading; while scoring, swerve aims the robot.
   */
  public static double rearToHubDegrees(Translation2d blue) {
    return FieldUtil.BLUE_HUB_TRANSLATION
        .minus(blue)
        .getAngle()
        .plus(Rotation2d.k180deg)
        .getDegrees();
  }

  private CompAutoField() {}
}
