package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.field.FieldGeometry;

/**
 * How the robot turns to a point's heading. The heading itself is the rotation of {@link
 * Goal#pose}. To aim at something, the robot code overrides the heading while driving instead; see
 * {@code Trailblazer.update}.
 *
 * @param offsetMeters where along the path the heading should be reached, relative to the point
 * @param direction which way to turn
 * @param gate {@code HARD} stops the robot at the point until it faces the heading
 * @param toleranceRadians allowed heading error when passing the point
 * @param angularSpeedTolerance allowed turn rate for a hard gate, in rad/s
 * @param dwellSeconds how long a hard gate must be satisfied
 * @param explicitTolerance whether the tolerance was set by the auto instead of the default
 */
public record HeadingPlan(
    double offsetMeters,
    TurnDirection direction,
    GatePolicy gate,
    double toleranceRadians,
    double angularSpeedTolerance,
    double dwellSeconds,
    boolean explicitTolerance) {
  public enum TurnDirection {
    SHORTEST,
    CW,
    CCW
  }

  public enum GatePolicy {
    SOFT,
    HARD
  }

  /** Shortest turn, reached at the point. */
  public static final HeadingPlan AT_POINT =
      new HeadingPlan(
          0, TurnDirection.SHORTEST, GatePolicy.SOFT, Math.toRadians(2.5), 0.10, 0.10, false);

  public HeadingPlan {
    requireNonNull(direction);
    requireNonNull(gate);
    checkArgument(
        Double.isFinite(offsetMeters)
            && Double.isFinite(toleranceRadians)
            && toleranceRadians >= 0
            && Double.isFinite(angularSpeedTolerance)
            && angularSpeedTolerance >= 0
            && Double.isFinite(dwellSeconds)
            && dwellSeconds >= 0,
        "Invalid heading plan");
  }

  /** The same plan on the Red side: a mirrored field mirrors the turn direction. */
  HeadingPlan flip(FieldGeometry field) {
    if (field.symmetry() != FieldGeometry.Symmetry.MIRROR_X
        || direction == TurnDirection.SHORTEST) {
      return this;
    }
    return new HeadingPlan(
        offsetMeters,
        direction == TurnDirection.CW ? TurnDirection.CCW : TurnDirection.CW,
        gate,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }
}
