package com.team581.trailblazer3.preview;

import static com.google.common.base.Preconditions.checkArgument;

import com.fasterxml.jackson.databind.JsonNode;
import com.google.common.collect.ImmutableMap;
import com.google.common.collect.ImmutableSet;
import com.google.common.collect.ImmutableSortedMap;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.system.plant.DCMotor;
import java.util.Map;
import java.util.TreeMap;
import org.jspecify.annotations.Nullable;

/**
 * Changes to a robot's {@link TrailblazerConfig}, so a preview can run Trailblazer on a drivetrain
 * that differs from its own or from the one it expects. Every number is optional: one left out
 * keeps the robot's own value. An unknown name is an error, so a typo never silently runs the
 * robot's own drivetrain.
 *
 * <p>Numbers use {@link TrailblazerConfig}'s names and units, ex. {@code {"massKg": 72,
 * "driveResponseLagSeconds": 0.095, "driveMotor": "Falcon500"}}.
 *
 * @param numbers numeric fields by name
 * @param motors {@code driveMotor} and {@code steerMotor} by motor name
 */
public record DriveProfile(Map<String, Double> numbers, Map<String, String> motors) {
  /** The robot's own drivetrain. */
  public static final DriveProfile NONE = new DriveProfile(ImmutableMap.of(), ImmutableMap.of());

  private static final ImmutableMap<String, DCMotor> MOTORS =
      ImmutableMap.<String, DCMotor>builder()
          .put("KrakenX60Foc", DCMotor.getKrakenX60Foc(1))
          .put("KrakenX60", DCMotor.getKrakenX60(1))
          .put("KrakenX44Foc", DCMotor.getKrakenX44Foc(1))
          .put("KrakenX44", DCMotor.getKrakenX44(1))
          .put("Falcon500Foc", DCMotor.getFalcon500Foc(1))
          .put("Falcon500", DCMotor.getFalcon500(1))
          .put("NEO", DCMotor.getNEO(1))
          .put("NeoVortex", DCMotor.getNeoVortex(1))
          .put("NEO550", DCMotor.getNeo550(1))
          .buildOrThrow();

  private static final ImmutableSet<String> NUMBER_NAMES =
      ImmutableSet.of(
          "massKg",
          "yawMoiKgMetersSq",
          "wheelRadiusMeters",
          "driveGearRatio",
          "steerGearRatio",
          "slipCurrentAmps",
          "staticFrictionVolts",
          "frictionLimit",
          "maxBrakingDeceleration",
          "driveResponseLagSeconds",
          "headingP",
          "headingD");

  private static final ImmutableSet<String> MOTOR_NAMES =
      ImmutableSet.of("driveMotor", "steerMotor");

  public DriveProfile {
    numbers = ImmutableSortedMap.copyOf(numbers);
    motors = ImmutableSortedMap.copyOf(motors);
    for (var name : numbers.keySet()) {
      checkArgument(NUMBER_NAMES.contains(name), "Unknown drive profile number %s", name);
      checkArgument(Double.isFinite(numbers.get(name)), "Drive profile %s is not finite", name);
    }
    for (var entry : motors.entrySet()) {
      checkArgument(
          MOTOR_NAMES.contains(entry.getKey()), "Unknown drive profile motor %s", entry.getKey());
      checkArgument(
          MOTORS.containsKey(entry.getValue()),
          "Unknown motor %s; use one of %s",
          entry.getValue(),
          MOTORS.keySet());
    }
  }

  public boolean isEmpty() {
    return numbers.isEmpty() && motors.isEmpty();
  }

  /**
   * Reads a profile from a preview request's JSON object.
   *
   * @throws IllegalArgumentException for an unknown name or a value of the wrong type
   */
  public static DriveProfile parse(@Nullable JsonNode node) {
    if (node == null || node.isNull()) {
      return NONE;
    }
    checkArgument(node.isObject(), "A drive profile must be a JSON object");
    var numbers = new TreeMap<String, Double>();
    var motors = new TreeMap<String, String>();
    for (var field : node.properties()) {
      String name = field.getKey();
      JsonNode value = field.getValue();
      if (MOTOR_NAMES.contains(name)) {
        checkArgument(value.isTextual(), "Drive profile %s must be a motor name", name);
        motors.put(name, value.asText());
      } else {
        checkArgument(NUMBER_NAMES.contains(name), "Unknown drive profile field %s", name);
        checkArgument(value.isNumber(), "Drive profile %s must be a number", name);
        numbers.put(name, value.asDouble());
      }
    }
    return new DriveProfile(numbers, motors);
  }

  /**
   * Returns {@code base} with this profile's changes.
   *
   * @throws IllegalArgumentException if the result is not a robot {@link TrailblazerConfig} allows
   */
  public TrailblazerConfig applyTo(TrailblazerConfig base) {
    if (isEmpty()) {
      return base;
    }
    var robot = base.robot();
    var carpet = base.carpet();
    return new TrailblazerConfig(
        new TrailblazerConfig.Robot(
            number("massKg", robot.massKg()),
            number("yawMoiKgMetersSq", robot.yawMoiKgMetersSq()),
            number("wheelRadiusMeters", robot.wheelRadiusMeters()),
            number("driveGearRatio", robot.driveGearRatio()),
            number("steerGearRatio", robot.steerGearRatio()),
            robot.modulePositionsMeters(),
            motor("driveMotor", robot.driveMotor()),
            motor("steerMotor", robot.steerMotor()),
            number("slipCurrentAmps", robot.slipCurrentAmps()),
            number("staticFrictionVolts", robot.staticFrictionVolts())),
        new TrailblazerConfig.Carpet(
            number("frictionLimit", carpet.frictionLimit()),
            number("maxBrakingDeceleration", carpet.maxBrakingDeceleration()),
            number("driveResponseLagSeconds", carpet.driveResponseLagSeconds()),
            number("headingP", carpet.headingP()),
            number("headingD", carpet.headingD())));
  }

  private double number(String name, double fallback) {
    Double value = numbers.get(name);
    return value == null ? fallback : value;
  }

  private DCMotor motor(String name, DCMotor fallback) {
    String motor = motors.get(name);
    return motor == null ? fallback : MOTORS.get(motor);
  }
}
