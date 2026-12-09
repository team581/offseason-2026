package frc.robot.swerve;

public enum SwerveState {
  MANUAL,
  WARMUP_SCORE,
  SCORE,
  WARMUP_FEED,
  FEED,
  /** A Trailblazer 3 segment owns the drivetrain during teleop (for example auto align). */
  TRAJECTORY
}
