package com.team581.trailblazer3.field;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.field.FieldGeometry.Symmetry;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.util.Units;
import java.util.ArrayList;
import java.util.List;

/**
 * 2025 Reefscape field dimensions and keepouts (reefs and coral stations), for previews and demos.
 */
public final class Field2025 {
  public static final FieldGeometry FIELD_2025 =
      new FieldGeometry(
          Units.inchesToMeters(690.875), Units.inchesToMeters(317.0), Symmetry.ROTATIONAL_180);

  /** Blue reef center. */
  public static final Translation2d BLUE_REEF = new Translation2d(4.489, 4.026);

  /** Distance from the reef center to the middle of each of its six faces. */
  public static final double REEF_APOTHEM_METERS = 0.832;

  private static final double CLEARANCE_MARGIN_METERS = 0.04;
  private static final double CORAL_STATION_X_METERS = 1.7;
  private static final double CORAL_STATION_Y_METERS = 1.25;

  /** Builds blue-field clearance for square bumpers with the given half-size in meters. */
  public static FieldClearance clearance(double bumperHalfSizeMeters) {
    double width = FIELD_2025.widthMeters();
    var blueReef = new ArrayList<Translation2d>();
    double circumradius = REEF_APOTHEM_METERS / Math.cos(Math.PI / 6);
    for (int i = 0; i < 6; i++) {
      double angle = Math.PI / 6 + i * Math.PI / 3;
      blueReef.add(BLUE_REEF.plus(new Translation2d(circumradius, Rotation2d.fromRadians(angle))));
    }
    var blueRightStation =
        ImmutableList.of(
            new Translation2d(0, 0),
            new Translation2d(CORAL_STATION_X_METERS, 0),
            new Translation2d(0, CORAL_STATION_Y_METERS));
    var blueLeftStation =
        ImmutableList.of(
            new Translation2d(0, width - CORAL_STATION_Y_METERS),
            new Translation2d(CORAL_STATION_X_METERS, width),
            new Translation2d(0, width));
    var keepouts = ImmutableList.of(blueReef, blueRightStation, blueLeftStation);
    var all = new ArrayList<List<Translation2d>>(keepouts);
    for (var blue : keepouts) {
      all.add(blue.stream().map(FIELD_2025::flipPoint).toList());
    }
    return new FieldClearance(
        FIELD_2025,
        bumperHalfSizeMeters,
        bumperHalfSizeMeters,
        CLEARANCE_MARGIN_METERS,
        all,
        ImmutableList.of(
            "blue-reef",
            "blue-right-coral-station",
            "blue-left-coral-station",
            "red-reef",
            "red-right-coral-station",
            "red-left-coral-station"));
  }

  private Field2025() {}
}
