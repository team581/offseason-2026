package com.team581.trailblazer3;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import com.team581.trailblazer3.field.FieldGeometry;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/**
 * Which way the robot should face at a point. Set with the segment builder ({@code face}, {@code
 * faceHub}, {@code headingTolerance}, ...).
 *
 * @param target what to face
 * @param offsetMeters where along the path the heading should be reached, relative to the point
 * @param direction which way to turn
 * @param gate {@code HARD} stops the robot at the point until it faces the heading
 * @param toleranceRadians allowed heading error when passing the point
 * @param angularSpeedTolerance allowed turn rate for a hard gate, in rad/s
 * @param dwellSeconds how long a hard gate must be satisfied
 * @param explicitTolerance whether the tolerance was set by the auto instead of the default
 */
public record HeadingPlan(
    Target target,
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

  public sealed interface Target {
    /** A field heading. */
    record Fixed(Rotation2d angle) implements Target {
      public Fixed {
        checkArgument(Double.isFinite(angle.getRadians()), "Invalid fixed heading");
      }
    }

    /** A field point, aimed at with a mechanism that is {@code mechanismOffset} from the front. */
    record Point(Translation2d target, Rotation2d mechanismOffset) implements Target {
      public Point {
        checkArgument(
            Double.isFinite(target.getNorm()) && Double.isFinite(mechanismOffset.getRadians()),
            "Invalid aim point");
      }
    }

    /** The direction the robot is driving. */
    record Travel() implements Target {}
  }

  public HeadingPlan {
    requireNonNull(target);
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

  /** Face a field heading, shortest turn, reached at the point. */
  public static HeadingPlan to(Rotation2d angle) {
    return of(new Target.Fixed(angle));
  }

  static HeadingPlan of(Target target) {
    return new HeadingPlan(
        target, 0, TurnDirection.SHORTEST, GatePolicy.SOFT, Math.toRadians(2.5), 0.10, 0.10, false);
  }

  HeadingPlan withOffset(double meters) {
    return new HeadingPlan(
        target,
        meters,
        direction,
        gate,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }

  HeadingPlan withDirection(TurnDirection turn) {
    return new HeadingPlan(
        target,
        offsetMeters,
        turn,
        gate,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }

  HeadingPlan withGate(GatePolicy policy) {
    return new HeadingPlan(
        target,
        offsetMeters,
        direction,
        policy,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }

  HeadingPlan withTolerance(Rotation2d tolerance) {
    return new HeadingPlan(
        target,
        offsetMeters,
        direction,
        gate,
        tolerance.getRadians(),
        angularSpeedTolerance,
        dwellSeconds,
        true);
  }

  /** Moves a plan written in a target's own frame onto {@code placement}. */
  HeadingPlan placedAt(Pose2d placement) {
    Target placed = target;
    if (target instanceof Target.Fixed fixed) {
      placed = new Target.Fixed(fixed.angle().plus(placement.getRotation()));
    } else if (target instanceof Target.Point aim) {
      placed =
          new Target.Point(
              aim.target().rotateBy(placement.getRotation()).plus(placement.getTranslation()),
              aim.mechanismOffset());
    }
    return new HeadingPlan(
        placed,
        offsetMeters,
        direction,
        gate,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }

  /** The same plan on the Red side. */
  HeadingPlan flip(FieldGeometry field) {
    Target flipped = target;
    if (target instanceof Target.Fixed fixed) {
      flipped =
          new Target.Fixed(
              field.flipPose(new Pose2d(Translation2d.kZero, fixed.angle())).getRotation());
    } else if (target instanceof Target.Point aim) {
      flipped = new Target.Point(field.flipPoint(aim.target()), aim.mechanismOffset());
    }
    TurnDirection mirrored = direction;
    if (field.symmetry() == FieldGeometry.Symmetry.MIRROR_X) {
      mirrored =
          switch (direction) {
            case CW -> TurnDirection.CCW;
            case CCW -> TurnDirection.CW;
            case SHORTEST -> TurnDirection.SHORTEST;
          };
    }
    return new HeadingPlan(
        flipped,
        offsetMeters,
        mirrored,
        gate,
        toleranceRadians,
        angularSpeedTolerance,
        dwellSeconds,
        explicitTolerance);
  }
}
