package com.team581.trailblazer3;

import com.team581.trailblazer3.math.ModuleResponse;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.jspecify.annotations.Nullable;

/**
 * Watches the robot drive and predicts where it will be {@link #HORIZON_LOOPS} loops from now from
 * where its wheels point, then measures how wrong it was. Nothing reads it to drive the robot: it
 * is for finding out, on a real robot, whether the prediction is good enough to use.
 */
public final class MotionPrediction {
  /** How the wheels' directions were known. */
  public enum Source {
    /** Measured this loop. */
    MODULES,
    /** Predicted on from the last measurement, which is too old. */
    PROPAGATED,
    /** Guessed from how the robot moves. The prediction is uncertain. */
    CHASSIS
  }

  /** One loop: what was measured, and the command sent after measuring it. */
  private record Loop(
      double time,
      Pose2d pose,
      ChassisSpeeds speeds,
      @Nullable ModuleSnapshot modules,
      ChassisSpeeds command) {}

  /** Long enough for a wheel to steer 90° and start pulling. */
  public static final int HORIZON_LOOPS = 5;

  /** Older wheel measurements than this are stale. */
  private static final double MAX_AGE_SECONDS = 0.04;

  /** How long to go on predicting from the last wheel measurement. */
  private static final double MAX_PROPAGATED_SECONDS = 0.10;

  private static final double MAX_LOOP_SECONDS = 0.10;

  private static double error(Pose2d predicted, Pose2d measured) {
    return Math.abs(
        MathUtil.angleModulus(
            predicted.getRotation().getRadians() - measured.getRotation().getRadians()));
  }

  private final ModuleResponse model;
  private final ModuleResponse wheels;
  private final int moduleCount;
  private final double period;
  private final Loop[] history = new Loop[HORIZON_LOOPS];
  private int recorded;
  private double measuredAt = Double.NaN;
  private Source source = Source.CHASSIS;
  private Pose2d predicted = Pose2d.kZero;
  private double misalignment;
  private double positionError = Double.NaN;
  private double headingError = Double.NaN;
  private double chassisPositionError = Double.NaN;

  private double chassisHeadingError = Double.NaN;

  public MotionPrediction(TrailblazerConfig config, double period) {
    model = new ModuleResponse(config, period);
    wheels = new ModuleResponse(config, period);
    moduleCount = config.robot().modulePositionsMeters().size();
    this.period = period;
  }

  /** How wrong predicting from robot speed alone was, for comparison with {@link #headingError}. */
  public double chassisHeadingError() {
    return chassisHeadingError;
  }

  /**
   * How wrong predicting from robot speed alone was, for comparison with {@link #positionError}.
   */
  public double chassisPositionError() {
    return chassisPositionError;
  }

  /** How wrong the heading predicted for now was, in rad, or NaN before there was one. */
  public double headingError() {
    return headingError;
  }

  /** How far the worst wheel points from its command, in rad. */
  public double misalignment() {
    return misalignment;
  }

  /**
   * Records one loop, after its command was sent.
   *
   * @param now the clock {@code modules} was timed on
   * @param modules the wheels, or null when they weren't measured
   * @param command field-relative speeds that were really sent to swerve
   */
  public void observe(
      double now,
      Pose2d pose,
      ChassisSpeeds fieldSpeeds,
      @Nullable ModuleSnapshot modules,
      ChassisSpeeds command) {
    var last = recorded == 0 ? null : history[(recorded - 1) % HORIZON_LOOPS];
    if (last != null && !(now > last.time() && now - last.time() <= MAX_LOOP_SECONDS)) {
      reset();
      last = null;
    }
    var fresh = isFresh(now, modules) ? modules : null;
    if (fresh != null) {
      measuredAt = now;
      source = Source.MODULES;
      wheels.start(pose, fresh);
    } else if (last != null && now - measuredAt <= MAX_PROPAGATED_SECONDS) {
      source = Source.PROPAGATED;
      wheels.step(last.command(), now - last.time());
    } else {
      source = Source.CHASSIS;
      wheels.start(pose, fieldSpeeds);
    }

    if (recorded >= HORIZON_LOOPS) {
      var from = history[recorded % HORIZON_LOOPS];
      if (from.modules() != null) {
        replay(from, from.modules(), now);
        positionError = model.pose().getTranslation().getDistance(pose.getTranslation());
        headingError = error(model.pose(), pose);
      } else {
        positionError = Double.NaN;
        headingError = Double.NaN;
      }
      replay(from, null, now);
      chassisPositionError = model.pose().getTranslation().getDistance(pose.getTranslation());
      chassisHeadingError = error(model.pose(), pose);
    }
    history[recorded % HORIZON_LOOPS] = new Loop(now, pose, fieldSpeeds, fresh, command);
    recorded++;

    if (fresh != null) {
      model.start(pose, fresh);
    } else {
      model.copyFrom(wheels, pose);
    }
    for (int i = 0; i < HORIZON_LOOPS; i++) {
      model.step(command, period);
      if (i == 0) {
        misalignment = model.misalignment();
      }
    }
    predicted = model.pose();
  }

  /** How wrong the position predicted for now was, in m, or NaN before there was one. */
  public double positionError() {
    return positionError;
  }

  /** Where the robot should be {@link #HORIZON_LOOPS} loops from now if its command stays put. */
  public Pose2d predictedPose() {
    return predicted;
  }

  /** Forgets everything, when the robot stops driving a path. */
  public void reset() {
    recorded = 0;
    measuredAt = Double.NaN;
    source = Source.CHASSIS;
    positionError = Double.NaN;
    headingError = Double.NaN;
    chassisPositionError = Double.NaN;
    chassisHeadingError = Double.NaN;
  }

  public Source source() {
    return source;
  }

  private boolean isFresh(double now, @Nullable ModuleSnapshot modules) {
    return modules != null
        && modules.isValid(moduleCount)
        && Math.abs(now - modules.timestampSeconds()) <= MAX_AGE_SECONDS;
  }

  /** Predicts from {@code from} to {@code now} with the commands that were really sent. */
  private void replay(Loop from, @Nullable ModuleSnapshot modules, double now) {
    if (modules != null) {
      model.start(from.pose(), modules);
    } else {
      model.start(from.pose(), from.speeds());
    }
    for (int i = 0; i < HORIZON_LOOPS; i++) {
      var loop = history[(recorded + i) % HORIZON_LOOPS];
      double end = i + 1 < HORIZON_LOOPS ? history[(recorded + i + 1) % HORIZON_LOOPS].time() : now;
      model.step(loop.command(), end - loop.time());
    }
  }
}
