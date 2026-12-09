package com.team581.trailblazer3.math;

import static com.team581.trailblazer3.math.DrivetrainLimits.headingGain;

import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.trajectory.TrapezoidProfile;

public final class HeadingPlanner {
  public record Result(State reference, double command, double acceleration) {}

  public record State(double angle, double velocity) {}

  /**
   * Steps a time-based turn using {@code translationSpeed} for kinematic {@code targetOmega} and
   * {@code budgetSpeed} for the rotation/translation split. The reference cruises below the command
   * cap so a robot that falls behind can catch up, and the command brakes for where the robot's
   * measured heading and (gyro) yaw rate will be after the drive's lag, not for the reference.
   */
  public static Result step(
      State reference,
      double target,
      double derivative,
      double measuredAngle,
      double measuredOmega,
      double previousOmega,
      double translationSpeed,
      double budgetSpeed,
      DrivetrainLimits limits,
      double dt) {
    double omegaLimit = limits.rotationSpeed(budgetSpeed);
    double alphaLimit = limits.rotationAccel(budgetSpeed);
    double targetOmega = MathUtil.clamp(derivative * translationSpeed, -omegaLimit, omegaLimit);
    double error = reference.angle() - target;
    double rate = reference.velocity() - targetOmega;
    double relativeLimit =
        error < 0 || (error == 0 && rate > 0) ? omegaLimit - targetOmega : omegaLimit + targetOmega;
    double nextRate = rate;
    if (alphaLimit > 1e-6) {
      if (relativeLimit <= 1e-4) {
        nextRate += MathUtil.clamp(-rate, -alphaLimit * dt, alphaLimit * dt);
      } else {
        var trapezoid =
            new TrapezoidProfile(new TrapezoidProfile.Constraints(relativeLimit, alphaLimit));
        nextRate =
            trapezoid.calculate(
                    dt, new TrapezoidProfile.State(error, rate), new TrapezoidProfile.State())
                .velocity;
      }
    }
    double desired = MathUtil.clamp(targetOmega + nextRate, -omegaLimit, omegaLimit);
    double nextOmega =
        reference.velocity()
            + MathUtil.clamp(desired - reference.velocity(), -alphaLimit * dt, alphaLimit * dt);
    double nextAngle = reference.angle() + (reference.velocity() + nextOmega) * dt / 2;
    double gain = headingGain(limits.headingP(), limits.lag(), dt);
    double measured = nextAngle + MathUtil.angleModulus(measuredAngle - nextAngle);
    double demand =
        MathUtil.clamp(
            nextOmega + gain * (nextAngle - measured), -limits.maxOmega(), limits.maxOmega());
    double direction = Math.signum(target - measured);
    if (demand * direction > 0) {
      double remaining = target - measured - measuredOmega * (1.5 * limits.lag() + dt / 2);
      double brake =
          Math.abs(targetOmega) + Math.sqrt(2 * alphaLimit * Math.max(0, direction * remaining));
      demand = direction * Math.min(Math.abs(demand), brake);
    }
    double command =
        previousOmega
            + MathUtil.clamp(
                demand - previousOmega, -limits.maxAlpha() * dt, limits.maxAlpha() * dt);
    return new Result(
        new State(nextAngle, nextOmega), command, (nextOmega - reference.velocity()) / dt);
  }

  /** Tracks a heading reference at measured path progress, with drive response compensation. */
  public static Result track(
      HeadingSchedule schedule,
      double progress,
      double measuredSpeed,
      double previousSpeed,
      Pose2d measuredPose,
      double measuredOmega,
      double previousOmega,
      DrivetrainLimits limits,
      double dt) {
    double speed = Math.max(0, measuredSpeed);
    var yaw = schedule.sample(progress);
    double rate = yaw.slope() * speed;
    double acceleration =
        MathUtil.clamp(
            (previousSpeed - speed) / Math.max(dt, limits.lag()),
            -limits.braking(),
            limits.acceleration(speed));

    double yawLag = 2 * limits.lag();
    double lead = yawLag + dt / 2;
    double futureSpeed = Math.max(0, speed + lead * acceleration);
    var future = schedule.sample(progress + lead * (speed + futureSpeed) / 2);
    double error = MathUtil.angleModulus(yaw.angle() - measuredPose.getRotation().getRadians());
    double demand =
        future.slope() * futureSpeed
            + limits.headingP() * error
            + limits.headingD() * (rate - measuredOmega);
    demand =
        schedule.brakeForHeadingHold(
            progress, yaw.angle() - error, futureSpeed, demand, limits.maxAlpha(), yawLag);
    double command =
        MathUtil.clamp(
            MathUtil.clamp(demand, -limits.maxOmega(), limits.maxOmega()),
            previousOmega - limits.maxAlpha() * dt,
            previousOmega + limits.maxAlpha() * dt);
    return new Result(
        new State(yaw.angle(), rate),
        command,
        yaw.curvature() * speed * speed + yaw.slope() * acceleration);
  }

  private HeadingPlanner() {}
}
