package com.team581.trailblazer3.preview;

import com.google.common.primitives.ImmutableDoubleArray;
import com.team581.trailblazer3.ModuleSnapshot;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.math.DrivetrainLimits;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;

/**
 * The preview's drivetrain: four swerve modules built only from {@link TrailblazerConfig}. Each
 * loop every module turns toward its commanded direction no faster than its steer motor allows, and
 * its wheel speed follows the command with the carpet's response lag, changing no faster than its
 * drive motor can push a quarter of the robot. The robot moves by the least-squares fit of the four
 * wheel velocities, so a wheel that has not finished turning pushes partly the wrong way. Wheels
 * never slip.
 *
 * <p>Module order is {@link TrailblazerConfig.Robot#modulePositionsMeters()}: front left, front
 * right, back left, back right. Angles are robot-relative radians, speeds are signed along the
 * angle. A new plant's wheels all point at 0, straight ahead. {@link #seed} points them somewhere
 * else, and {@link #match} points them along a motion the robot already has.
 */
final class SwervePlant {
  /** Below this commanded wheel speed a module keeps its direction, as WPILib kinematics does. */
  private static final double HOLD_SPEED = 1e-6;

  private final int count;
  private final double[] rx;
  private final double[] ry;
  private final double[] angle;
  private final double[] speed;
  private final double[] scratch;
  private final double steerStep;
  private final double responseAlpha;
  private final double dt;
  private final DrivetrainLimits limits;
  // Inverse of AᵀA for the wheel-velocity fit, where each module adds the rows
  // [1, 0, -ry] and [0, 1, rx] for (vx, vy, ω).
  private final double[][] fit = new double[3][3];

  /** Heading at the last step, so the wheels' velocities can be held still on the field. */
  private double lastHeadingRadians = Double.NaN;

  private double vx;
  private double vy;
  private double omega;

  SwervePlant(TrailblazerConfig config, double dt) {
    var positions = config.robot().modulePositionsMeters();
    count = positions.size();
    rx = new double[count];
    ry = new double[count];
    for (int i = 0; i < count; i++) {
      rx[i] = positions.get(i).getX();
      ry[i] = positions.get(i).getY();
    }
    angle = new double[count];
    speed = new double[count];
    scratch = new double[2 * count];
    this.dt = dt;
    limits = DrivetrainLimits.derive(config, dt);
    steerStep = limits.steerRate() * dt;
    responseAlpha = -Math.expm1(-dt / config.carpet().driveResponseLagSeconds());
    invertFit();
  }

  private void invertFit() {
    double sumX = 0;
    double sumY = 0;
    double sumR = 0;
    for (int i = 0; i < count; i++) {
      sumX += rx[i];
      sumY += ry[i];
      sumR += rx[i] * rx[i] + ry[i] * ry[i];
    }
    double[][] m = {{count, 0, -sumY}, {0, count, sumX}, {-sumY, sumX, sumR}};
    double det =
        m[0][0] * (m[1][1] * m[2][2] - m[1][2] * m[2][1])
            - m[0][1] * (m[1][0] * m[2][2] - m[1][2] * m[2][0])
            + m[0][2] * (m[1][0] * m[2][1] - m[1][1] * m[2][0]);
    for (int r = 0; r < 3; r++) {
      for (int c = 0; c < 3; c++) {
        // Cofactor of m[c][r], transposed, over the determinant.
        int r1 = (c + 1) % 3;
        int r2 = (c + 2) % 3;
        int c1 = (r + 1) % 3;
        int c2 = (r + 2) % 3;
        fit[r][c] = (m[r1][c1] * m[r2][c2] - m[r1][c2] * m[r2][c1]) / det;
      }
    }
  }

  private void refit() {
    double b0 = 0;
    double b1 = 0;
    double b2 = 0;
    for (int i = 0; i < count; i++) {
      double wx = speed[i] * Math.cos(angle[i]);
      double wy = speed[i] * Math.sin(angle[i]);
      b0 += wx;
      b1 += wy;
      b2 += -ry[i] * wx + rx[i] * wy;
    }
    vx = fit[0][0] * b0 + fit[0][1] * b1 + fit[0][2] * b2;
    vy = fit[1][0] * b0 + fit[1][1] * b1 + fit[1][2] * b2;
    omega = fit[2][0] * b0 + fit[2][1] * b1 + fit[2][2] * b2;
  }

  /** Robot-relative module directions in radians, the input the robot gives Trailblazer. */
  double[] angles() {
    return angle.clone();
  }

  /**
   * Writes the module states {@code command} (field-relative) asks for at {@code heading} into
   * {@code out} as {@code [angle, speed]} per module. Each module takes the shorter of the two
   * directions from where it points now, reversing its wheel when that is shorter.
   */
  void commanded(ChassisSpeeds command, Rotation2d heading, double[] out) {
    double cos = heading.getCos();
    double sin = heading.getSin();
    double cvx = command.vxMetersPerSecond * cos + command.vyMetersPerSecond * sin;
    double cvy = -command.vxMetersPerSecond * sin + command.vyMetersPerSecond * cos;
    double cw = command.omegaRadiansPerSecond;
    for (int i = 0; i < count; i++) {
      double wx = cvx - cw * ry[i];
      double wy = cvy + cw * rx[i];
      double target = Math.hypot(wx, wy);
      double direction = angle[i];
      if (target > HOLD_SPEED) {
        direction = Math.atan2(wy, wx);
        if (Math.abs(MathUtil.angleModulus(direction - angle[i])) > Math.PI / 2) {
          direction = MathUtil.angleModulus(direction + Math.PI);
          target = -target;
        }
      } else {
        target = 0;
      }
      out[2 * i] = direction;
      out[2 * i + 1] = target;
    }
  }

  /** The robot's motion, field-relative at {@code heading}. */
  ChassisSpeeds fieldSpeeds(Rotation2d heading) {
    double cos = heading.getCos();
    double sin = heading.getSin();
    return new ChassisSpeeds(vx * cos - vy * sin, vx * sin + vy * cos, omega);
  }

  /**
   * Points every module along the motion {@code fieldSpeeds} has at {@code heading}, after a push
   * or a start offset changed the robot's speed directly, so the wheels don't fight it.
   */
  void match(ChassisSpeeds fieldSpeeds, Rotation2d heading) {
    lastHeadingRadians = heading.getRadians();
    commanded(fieldSpeeds, heading, scratch);
    for (int i = 0; i < count; i++) {
      angle[i] = scratch[2 * i];
      speed[i] = scratch[2 * i + 1];
    }
    refit();
  }

  int moduleCount() {
    return count;
  }

  /**
   * Points the wheels the way {@code start} says, with the robot moving as those wheels carry it.
   */
  void seed(ModuleStart start) {
    var positions = limits.robot().modulePositionsMeters();
    for (int i = 0; i < count; i++) {
      angle[i] = MathUtil.angleModulus(start.angle(i, positions.get(i)));
      speed[i] = start.speed(i);
    }
    refit();
  }

  /** The wheels as the robot would measure them. */
  ModuleSnapshot snapshot(double timeSeconds) {
    return new ModuleSnapshot(
        timeSeconds,
        ImmutableDoubleArray.copyOf(angle),
        ImmutableDoubleArray.copyOf(speed),
        vx,
        vy,
        omega);
  }

  /** Writes each module's {@code [angle, speed]} into {@code out}. */
  void states(double[] out) {
    for (int i = 0; i < count; i++) {
      out[2 * i] = angle[i];
      out[2 * i + 1] = speed[i];
    }
  }

  /** Moves every module one loop toward what {@code command} asks for, then refits the robot. */
  void step(ChassisSpeeds command, Rotation2d heading) {
    double cos = heading.getCos();
    double sin = heading.getSin();
    double cvx = command.vxMetersPerSecond * cos + command.vyMetersPerSecond * sin;
    double cvy = -command.vxMetersPerSecond * sin + command.vyMetersPerSecond * cos;
    double cw = command.omegaRadiansPerSecond;
    // The lag is fitted with the chassis velocity lagging in the field frame, so each wheel's
    // velocity lags the same way: as the robot turns, the part of a wheel's velocity that moves the
    // robot stays put on the field, and the part that spins it turns with the robot. Lagging all of
    // it in the robot frame would skew the path sideways whenever the robot spins, which the fitted
    // lag does not account for.
    double turned =
        Double.isNaN(lastHeadingRadians)
            ? 0.0
            : MathUtil.angleModulus(heading.getRadians() - lastHeadingRadians);
    lastHeadingRadians = heading.getRadians();
    double turnCos = Math.cos(turned);
    double turnSin = Math.sin(turned);
    for (int i = 0; i < count; i++) {
      double spinX = -omega * ry[i];
      double spinY = omega * rx[i];
      double moveX = speed[i] * Math.cos(angle[i]) - spinX;
      double moveY = speed[i] * Math.sin(angle[i]) - spinY;
      double wx = moveX * turnCos + moveY * turnSin + spinX;
      double wy = -moveX * turnSin + moveY * turnCos + spinY;
      // The wheel's velocity follows the command with the carpet's lag, the same first-order
      // response the lag is fitted to, so a robot whose wheels keep up moves as it always has.
      double dx = responseAlpha * (cvx - cw * ry[i] - wx);
      double dy = responseAlpha * (cvy + cw * rx[i] - wy);
      double lx = wx + dx;
      double ly = wy + dy;
      // The drive motor only changes how fast the wheel spins: speeding up is limited by the motor
      // at the wheel's speed, slowing down by its current limit. Turning the velocity is the steer
      // motor's and the carpet's job.
      double now = Math.abs(speed[i]);
      double next = Math.hypot(lx, ly);
      double allowed =
          next > now
              ? Math.min(next, now + limits.moduleMotor(now) * dt)
              : Math.max(next, now - limits.moduleMotor(0) * dt);
      if (next > HOLD_SPEED) {
        lx *= allowed / next;
        ly *= allowed / next;
      }
      // The wheel turns toward that velocity no faster than its steer motor, and pushes along
      // where it points.
      if (Math.hypot(lx, ly) > HOLD_SPEED) {
        double target = Math.atan2(ly, lx);
        double turn = MathUtil.angleModulus(target - angle[i]);
        if (Math.abs(turn) > Math.PI / 2) {
          turn = MathUtil.angleModulus(turn + Math.PI);
        }
        angle[i] = MathUtil.angleModulus(angle[i] + MathUtil.clamp(turn, -steerStep, steerStep));
      }
      speed[i] = lx * Math.cos(angle[i]) + ly * Math.sin(angle[i]);
    }
    refit();
  }
}
