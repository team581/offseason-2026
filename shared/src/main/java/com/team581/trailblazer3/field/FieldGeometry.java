package com.team581.trailblazer3.field;

import static com.google.common.base.Preconditions.checkArgument;
import static java.util.Objects.requireNonNull;

import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

/** Field size and how the Red side mirrors the Blue side. */
public record FieldGeometry(double lengthMeters, double widthMeters, Symmetry symmetry) {
  /** How a Blue pose becomes the matching Red pose. */
  public enum Symmetry {
    /** Red is Blue turned 180° around the field center (2026). */
    ROTATIONAL_180,
    /** Red is Blue mirrored across the center line (2025). */
    MIRROR_X
  }

  public FieldGeometry {
    requireNonNull(symmetry);
    checkArgument(
        Double.isFinite(lengthMeters)
            && Double.isFinite(widthMeters)
            && lengthMeters > 0
            && widthMeters > 0,
        "Invalid field dimensions");
  }

  public Translation2d flipPoint(Translation2d point) {
    return new Translation2d(
        lengthMeters - point.getX(),
        symmetry == Symmetry.MIRROR_X ? point.getY() : widthMeters - point.getY());
  }

  public Pose2d flipPose(Pose2d pose) {
    return new Pose2d(
        flipPoint(pose.getTranslation()),
        symmetry == Symmetry.MIRROR_X
            ? Rotation2d.kPi.minus(pose.getRotation())
            : pose.getRotation().plus(Rotation2d.kPi));
  }
}
