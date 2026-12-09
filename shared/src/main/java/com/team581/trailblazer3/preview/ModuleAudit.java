package com.team581.trailblazer3.preview;

import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.math.DrivetrainLimits;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.jspecify.annotations.Nullable;

/**
 * Checks commanded steps against each module's speed, traction, motor, and steering limits, using
 * the same {@link DrivetrainLimits} functions the follower plans with. It proves the follower obeys
 * its own model, not that the model matches the carpet.
 */
public final class ModuleAudit {
  /** A module asked for more than a limit allows. */
  public record Violation(int module, String limit, double value, double allowed) {
    @Override
    public String toString() {
      return "module %d %s %.3f > %.3f".formatted(module, limit, value, allowed);
    }
  }

  /** Checks one step from {@code from} to {@code to}, both field relative, held for {@code dt}. */
  public static @Nullable Violation check(
      DrivetrainLimits limits, ChassisSpeeds from, ChassisSpeeds to, double heading, double dt) {
    double tolerance = 1e-6;
    double c = limits.inertiaShare();
    double ax = (to.vxMetersPerSecond - from.vxMetersPerSecond) / dt;
    double ay = (to.vyMetersPerSecond - from.vyMetersPerSecond) / dt;
    double alpha = (to.omegaRadiansPerSecond - from.omegaRadiansPerSecond) / dt;
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    double turned = from.omegaRadiansPerSecond * dt;
    for (int i = 0; i < limits.moduleCount(); i++) {
      double ex = limits.leverX(i, cos, sin);
      double ey = limits.leverY(i, cos, sin);
      double wx = to.vxMetersPerSecond + to.omegaRadiansPerSecond * ex;
      double wy = to.vyMetersPerSecond + to.omegaRadiansPerSecond * ey;
      double wheel = Math.hypot(wx, wy);
      if (wheel > limits.maxWheelSpeed() + tolerance) {
        return new Violation(i, "speed", wheel, limits.maxWheelSpeed());
      }
      double fx = ax + c * alpha * ex;
      double fy = ay + c * alpha * ey;
      double force = Math.hypot(fx, fy);
      if (force > limits.friction() * (1 + tolerance) + tolerance) {
        return new Violation(i, "traction", force, limits.friction());
      }
      // The previous command at this heading: where the wheel points and how fast it turns now.
      double ox = from.vxMetersPerSecond + from.omegaRadiansPerSecond * ex;
      double oy = from.vyMetersPerSecond + from.omegaRadiansPerSecond * ey;
      double fromWheel = Math.hypot(ox, oy);
      if (fromWheel > 1e-3) {
        double drive = (fx * ox + fy * oy) / fromWheel;
        double motor = limits.moduleMotor(fromWheel);
        if (drive > motor * (1 + tolerance) + tolerance) {
          return new Violation(i, "motor", drive, motor);
        }
      }
      if (wheel > DrivetrainLimits.STEER_DEADBAND && fromWheel > DrivetrainLimits.STEER_DEADBAND) {
        // Robot-relative wheel directions, modulo a half turn: a module can reverse its drive.
        double turn = Math.abs(Math.atan2(ox * wy - oy * wx, ox * wx + oy * wy) - turned);
        turn = Math.abs(Math.IEEEremainder(turn, Math.PI));
        double allowed = limits.steerRate() * dt;
        if (turn > allowed + 1e-6) {
          return new Violation(i, "steering", turn / dt, limits.steerRate());
        }
      }
    }
    return null;
  }

  /**
   * Checks the step a tick commanded. Steps reported infeasible, and ticks that are not running,
   * are not checked: the spec allows them to use the recovery command.
   *
   * @param heading robot heading when the command was made, in radians
   */
  public static @Nullable Violation check(
      DrivetrainLimits limits, TickResult tick, double heading) {
    var step = tick.velocityStep();
    if (tick.infeasible()
        || tick.status() != TickResult.RuntimeStatus.RUNNING
        || step.durationSeconds() <= 0) {
      return null;
    }
    return check(
        limits,
        new ChassisSpeeds(step.startVx(), step.startVy(), step.startOmega()),
        tick.commandedFieldSpeeds(),
        heading,
        step.durationSeconds());
  }

  private ModuleAudit() {}
}
