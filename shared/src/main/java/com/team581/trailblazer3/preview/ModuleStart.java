package com.team581.trailblazer3.preview;

import static com.google.common.base.Preconditions.checkArgument;

import com.fasterxml.jackson.annotation.JsonIgnoreProperties;
import com.google.common.collect.ImmutableList;
import edu.wpi.first.math.geometry.Translation2d;
import java.util.List;
import java.util.Locale;

/**
 * Where the simulated wheels point when a preview starts. A robot that is standing still can have
 * its wheels pointing anywhere, and that changes how quickly it gets going.
 *
 * <p>Wheel order is front left, front right, back left, back right.
 *
 * @param preset {@code FORWARD}, {@code SIDEWAYS}, {@code TANGENT} (ready to turn in place), {@code
 *     X} (locked), or {@code CUSTOM} to use {@code angles} and {@code speeds}
 * @param angles robot-relative wheel directions in radians, for {@code CUSTOM}
 * @param speeds wheel speeds in m/s, signed along the direction; empty means stopped
 */
@JsonIgnoreProperties(ignoreUnknown = true)
public record ModuleStart(String preset, List<Double> angles, List<Double> speeds) {
  /** Wheels straight ahead: what the preview assumes unless told otherwise. */
  public static final ModuleStart FORWARD =
      new ModuleStart("FORWARD", ImmutableList.of(), ImmutableList.of());

  public ModuleStart {
    preset = preset == null || preset.isBlank() ? "FORWARD" : preset.toUpperCase(Locale.ROOT);
    angles = angles == null ? ImmutableList.of() : ImmutableList.copyOf(angles);
    speeds = speeds == null ? ImmutableList.of() : ImmutableList.copyOf(speeds);
    checkArgument(
        List.of("FORWARD", "SIDEWAYS", "TANGENT", "X", "CUSTOM").contains(preset),
        "Unknown wheel start %s",
        preset);
    checkArgument(
        !preset.equals("CUSTOM")
            || (angles.size() == 4 && (speeds.isEmpty() || speeds.size() == 4)),
        "A custom wheel start needs 4 angles, and 4 speeds or none");
    for (var values : List.of(angles, speeds)) {
      checkArgument(values.stream().allMatch(Double::isFinite), "Wheel starts must be finite");
    }
  }

  /** Robot-relative direction of the wheel at {@code position}, module {@code i}. */
  double angle(int i, Translation2d position) {
    return switch (preset) {
      case "SIDEWAYS" -> Math.PI / 2;
      case "TANGENT" -> Math.atan2(position.getX(), -position.getY());
      case "X" -> Math.atan2(position.getY(), position.getX());
      case "CUSTOM" -> angles.get(i);
      default -> 0;
    };
  }

  double speed(int i) {
    return preset.equals("CUSTOM") && !speeds.isEmpty() ? speeds.get(i) : 0;
  }
}
