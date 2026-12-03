package frc.robot.shooter_hood;

public enum ShooterHoodState {
  UNHOMED,
  HOMING,
  IDLE,
  SCORING,
  FEEDING,
  /** Slow Motion Magic move that stands in for a slow mechanism during auto align. */
  ALIGN_DEMO;
}
