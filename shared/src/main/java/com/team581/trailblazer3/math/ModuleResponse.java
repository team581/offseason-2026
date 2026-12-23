package com.team581.trailblazer3.math;

import com.team581.trailblazer3.ModuleSnapshot;
import com.team581.trailblazer3.TrailblazerConfig;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * Predicts how the robot will really move for the next few loops, given where its wheels point now.
 * The robot eases toward the command with the carpet's response lag. Each wheel steers toward that
 * motion no faster than its steer motor allows, or takes the shorter way and rolls backward, and
 * only pushes along the direction it points. The robot moves by the least-squares fit of the four
 * wheels, no faster than the carpet's grip allows.
 *
 * <p>It is only a prediction: nothing that commands the robot reads it. The preview's simulated
 * drivetrain is separate code but assumes the same kind of lag, so agreeing with it does not show
 * that the real robot moves this way. Only logs from the robot can.
 */
public final class ModuleResponse {
  /** Below this commanded wheel speed a wheel keeps its direction. */
  private static final double HOLD_SPEED = 1e-3;

  private final int count;
  private final double[] rx;
  private final double[] ry;
  private final double[] angle;
  private final double[] speed;
  private final boolean[] unknown;
  private final DrivetrainLimits limits;
  private final double lag;
  private final double centerX;
  private final double centerY;
  private final double spread;

  private double x;
  private double y;
  private double heading;
  private double vx;
  private double vy;
  private double omega;
  private double misalignment;

  public ModuleResponse(TrailblazerConfig config, double nominalDt) {
    var positions = config.robot().modulePositionsMeters();
    count = positions.size();
    rx = new double[count];
    ry = new double[count];
    angle = new double[count];
    speed = new double[count];
    unknown = new boolean[count];
    double sumX = 0;
    double sumY = 0;
    for (int i = 0; i < count; i++) {
      rx[i] = positions.get(i).getX();
      ry[i] = positions.get(i).getY();
      sumX += rx[i];
      sumY += ry[i];
    }
    centerX = sumX / count;
    centerY = sumY / count;
    double sum = 0;
    for (int i = 0; i < count; i++) {
      sum += Math.pow(rx[i] - centerX, 2) + Math.pow(ry[i] - centerY, 2);
    }
    spread = sum;
    limits = DrivetrainLimits.derive(config, nominalDt);
    lag = config.carpet().driveResponseLagSeconds();
  }

  /** The predicted wheel direction of module {@code i}, in rad. */
  public double angle(int i) {
    return angle[i];
  }

  /** Takes over where {@code other} has got to, from {@code pose}. */
  public void copyFrom(ModuleResponse other, Pose2d pose) {
    startAt(pose);
    for (int i = 0; i < count; i++) {
      angle[i] = other.angle[i];
      speed[i] = other.speed[i];
      unknown[i] = other.unknown[i];
    }
    vx = other.vx;
    vy = other.vy;
    omega = other.omega;
  }

  /** The predicted motion, relative to the field. */
  public ChassisSpeeds fieldSpeeds() {
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    return new ChassisSpeeds(vx * cos - vy * sin, vx * sin + vy * cos, omega);
  }

  /** How far the worst wheel still had to steer at the end of the last step, in rad. */
  public double misalignment() {
    return misalignment;
  }

  public Pose2d pose() {
    return new Pose2d(x, y, Rotation2d.fromRadians(heading));
  }

  /** The predicted wheel speed of module {@code i}, in m/s along its angle. */
  public double speed(int i) {
    return speed[i];
  }

  /**
   * Starts predicting without knowing the wheels: they point along the robot's motion, and a wheel
   * that is still points wherever it is first commanded.
   */
  public void start(Pose2d pose, ChassisSpeeds fieldSpeeds) {
    startAt(pose);
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    vx = fieldSpeeds.vxMetersPerSecond * cos + fieldSpeeds.vyMetersPerSecond * sin;
    vy = -fieldSpeeds.vxMetersPerSecond * sin + fieldSpeeds.vyMetersPerSecond * cos;
    omega = fieldSpeeds.omegaRadiansPerSecond;
    for (int i = 0; i < count; i++) {
      double wx = vx - omega * ry[i];
      double wy = vy + omega * rx[i];
      speed[i] = Math.hypot(wx, wy);
      unknown[i] = speed[i] < DrivetrainLimits.STEER_DEADBAND;
      angle[i] = unknown[i] ? 0 : Math.atan2(wy, wx);
    }
  }

  /** Starts predicting from measured wheels. */
  public void start(Pose2d pose, ModuleSnapshot measured) {
    startAt(pose);
    for (int i = 0; i < count; i++) {
      angle[i] = measured.angles().get(i);
      speed[i] = measured.speeds().get(i);
      unknown[i] = false;
    }
    vx = measured.vx();
    vy = measured.vy();
    omega = measured.omega();
  }

  /** Predicts {@code dt} more seconds of the drivetrain being sent {@code fieldCommand}. */
  public void step(ChassisSpeeds fieldCommand, double dt) {
    double cos = Math.cos(heading);
    double sin = Math.sin(heading);
    double commandX = fieldCommand.vxMetersPerSecond * cos + fieldCommand.vyMetersPerSecond * sin;
    double commandY = -fieldCommand.vxMetersPerSecond * sin + fieldCommand.vyMetersPerSecond * cos;
    // The response lag is fitted to the whole robot's velocity, direction included, so the robot
    // eases toward the command and the wheels are left to keep up with that.
    double response = -Math.expm1(-dt / lag);
    double nextX = vx + response * (commandX - vx);
    double nextY = vy + response * (commandY - vy);
    double nextOmega = omega + response * (fieldCommand.omegaRadiansPerSecond - omega);
    double steer = limits.steerRate() * dt;
    misalignment = 0;
    for (int i = 0; i < count; i++) {
      double wx = nextX - nextOmega * ry[i];
      double wy = nextY + nextOmega * rx[i];
      double wanted = Math.hypot(wx, wy);
      if (wanted > HOLD_SPEED) {
        double direction = Math.atan2(wy, wx);
        if (unknown[i]) {
          angle[i] = direction;
          unknown[i] = false;
        }
        double turn = MathUtil.angleModulus(direction - angle[i]);
        if (Math.abs(turn) > Math.PI / 2) {
          // The wheel turns the shorter way and rolls backward.
          turn = MathUtil.angleModulus(turn + Math.PI);
          wanted = -wanted;
        }
        double turned = MathUtil.clamp(turn, -steer, steer);
        angle[i] = MathUtil.angleModulus(angle[i] + turned);
        misalignment = Math.max(misalignment, Math.abs(turn - turned));
        wanted *= Math.cos(turn - turned);
      } else {
        wanted = 0;
      }
      double change = wanted - speed[i];
      boolean speedingUp = change * speed[i] >= 0;
      double most = limits.moduleMotor(speedingUp ? Math.abs(speed[i]) : 0) * dt;
      speed[i] += MathUtil.clamp(change, -most, most);
    }

    double oldX = vx * cos - vy * sin;
    double oldY = vx * sin + vy * cos;
    double oldOmega = omega;
    fit();
    // The wheels can't pull the robot harder than the carpet grips them.
    omega =
        MathUtil.clamp(omega, oldOmega - limits.maxAlpha() * dt, oldOmega + limits.maxAlpha() * dt);
    double dx = vx * cos - vy * sin - oldX;
    double dy = vx * sin + vy * cos - oldY;
    double pull = Math.hypot(dx, dy);
    double most = limits.friction() * dt;
    double kept = pull > most ? most / pull : 1;
    double fieldX = oldX + kept * dx;
    double fieldY = oldY + kept * dy;
    x += fieldX * dt;
    y += fieldY * dt;
    heading += omega * dt;
    double newCos = Math.cos(heading);
    double newSin = Math.sin(heading);
    vx = fieldX * newCos + fieldY * newSin;
    vy = -fieldX * newSin + fieldY * newCos;
  }

  /** Finds the robot motion that best matches the four wheels, about their center. */
  private void fit() {
    double sumX = 0;
    double sumY = 0;
    double torque = 0;
    for (int i = 0; i < count; i++) {
      double wx = speed[i] * Math.cos(angle[i]);
      double wy = speed[i] * Math.sin(angle[i]);
      sumX += wx;
      sumY += wy;
      torque += (rx[i] - centerX) * wy - (ry[i] - centerY) * wx;
    }
    omega = torque / spread;
    vx = sumX / count + omega * centerY;
    vy = sumY / count - omega * centerX;
  }

  private void startAt(Pose2d pose) {
    x = pose.getX();
    y = pose.getY();
    heading = pose.getRotation().getRadians();
    misalignment = 0;
  }
}
