package frc.robot.auto_align;

public enum AutoAlignState {
  /** Align button not held; the driver has the drivetrain. */
  IDLE,
  /** Target locked; planning the first path while holding position. */
  PLANNING,
  /** Driving to or holding at the target's wait point until the mechanism is ready. */
  WAITING,
  /** Driving to the target's final pose. */
  ALIGNING,
  /** The path to the final pose has completed. */
  ALIGNED,
  /** The path couldn't be planned. The robot holds still; release and press again to retry. */
  FAILED
}
