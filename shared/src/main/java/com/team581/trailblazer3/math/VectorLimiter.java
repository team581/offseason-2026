package com.team581.trailblazer3.math;

import com.team581.trailblazer3.TickResult.LimitingFactor;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;

public final class VectorLimiter {
  public record Result(Translation2d velocity, boolean infeasible, LimitingFactor limitingFactor) {}

  /** Reusable scratch buffers for zero-allocation calls to {@link #project}. */
  public static final class Workspace {
    private double[] cx = new double[0];
    private double[] cy = new double[0];
    private double[] cr = new double[0];
    private final Search search = new Search();
    private final double[] cone = new double[4];

    private void ensureCapacity(int diskCount) {
      if (cx.length < diskCount) {
        cx = new double[diskCount];
        cy = new double[diskCount];
        cr = new double[diskCount];
      }
    }
  }

  private static final class Search {
    double desiredX;
    double desiredY;
    double[] cx;
    double[] cy;
    double[] cr;
    int diskCount;
    double normalX;
    double normalY;
    double floor;
    boolean hasBest;
    double bestX;
    double bestY;
    double distance;

    void consider(double x, double y) {
      if (x * normalX + y * normalY < floor - EPSILON) {
        return;
      }
      for (int i = 0; i < diskCount; i++) {
        if (Math.hypot(cx[i] - x, cy[i] - y) > cr[i] + EPSILON) {
          return;
        }
      }
      // Sideways error steers off the line and costs more than the same error in speed.
      double ex = x - desiredX;
      double ey = y - desiredY;
      double desired = Math.hypot(desiredX, desiredY);
      double error =
          desired < EPSILON
              ? Math.hypot(ex, ey)
              : Math.hypot(
                  (ex * desiredX + ey * desiredY) / desired,
                  SIDEWAYS_WEIGHT * (ey * desiredX - ex * desiredY) / desired);
      if (error < distance) {
        hasBest = true;
        bestX = x;
        bestY = y;
        distance = error;
      }
    }

    void reset(
        double desiredX,
        double desiredY,
        double[] cx,
        double[] cy,
        double[] cr,
        int diskCount,
        double normalX,
        double normalY,
        double floor) {
      this.desiredX = desiredX;
      this.desiredY = desiredY;
      this.cx = cx;
      this.cy = cy;
      this.cr = cr;
      this.diskCount = diskCount;
      this.normalX = normalX;
      this.normalY = normalY;
      this.floor = floor;
      this.hasBest = false;
      this.bestX = 0.0;
      this.bestY = 0.0;
      this.distance = Double.POSITIVE_INFINITY;
    }
  }

  private static final double SIDEWAYS_WEIGHT = 3.0;

  private static final double EPSILON = 1e-9;

  /** Radius of the disk standing in for a module's motor half-plane; flat to 1e-4 m/s. */
  private static final double HALF_PLANE_RADIUS = 1e5;

  /**
   * Projects {@code desired} onto what every module allows this loop: one traction disk and one
   * wheel speed disk per module, a motor limit along each module's wheel, the top speed, and the
   * braking floor. {@code alpha} is the planned turn acceleration and {@code omega} the planned
   * turn rate; heading correction gets what is left afterward. {@code previousOmega} is last loop's
   * command, which sets where each wheel points now.
   */
  public static Result project(
      Translation2d desired,
      Translation2d previous,
      Rotation2d heading,
      double previousOmega,
      double omega,
      double alpha,
      DrivetrainLimits limits,
      double dt,
      Workspace workspace) {
    double prevX = previous.getX();
    double prevY = previous.getY();
    double desiredX = desired.getX();
    double desiredY = desired.getY();
    double speed = Math.hypot(prevX, prevY);
    double normalX = speed > 1e-6 ? prevX / speed : 0.0;
    double normalY = speed > 1e-6 ? prevY / speed : 0.0;
    double floor = speed > 1e-6 ? speed - limits.braking() * dt : 0.0;
    double ceiling = Math.min(limits.maxSpeed(), speed + limits.accelerationCeiling() * dt);

    int moduleCount = limits.moduleCount();
    workspace.ensureCapacity(1 + 5 * moduleCount);
    double[] cx = workspace.cx;
    double[] cy = workspace.cy;
    double[] cr = workspace.cr;
    cx[0] = 0.0;
    cy[0] = 0.0;
    cr[0] = ceiling;
    int diskCount = 1;
    double cosH = heading.getCos();
    double sinH = heading.getSin();
    double lean = limits.inertiaShare() * alpha * dt;
    for (int i = 0; i < moduleCount; i++) {
      double ex = limits.leverX(i, cosH, sinH);
      double ey = limits.leverY(i, cosH, sinH);
      cx[1 + i] = prevX - lean * ex;
      cy[1 + i] = prevY - lean * ey;
      cr[1 + i] = limits.friction() * dt;
      cx[1 + moduleCount + i] = -omega * ex;
      cy[1 + moduleCount + i] = -omega * ey;
      cr[1 + moduleCount + i] = limits.maxWheelSpeed();
    }
    diskCount += 2 * moduleCount;
    int planes = diskCount;
    diskCount =
        addPlanes(
            planes, prevX, prevY, previousOmega, omega, cosH, sinH, limits, dt, workspace, true);
    var search = workspace.search;
    if (!solve(search, desiredX, desiredY, normalX, normalY, floor, speed, cx, cy, cr, diskCount)
        && omega == previousOmega) {
      // Steering is a lag, not a force: when it leaves no room even with the turn held (the caller
      // retries a changed turn first), it is dropped.
      int motorOnly =
          addPlanes(
              planes, prevX, prevY, previousOmega, omega, cosH, sinH, limits, dt, workspace, false);
      if (motorOnly < diskCount) {
        diskCount = motorOnly;
        solve(search, desiredX, desiredY, normalX, normalY, floor, speed, cx, cy, cr, diskCount);
      }
    }
    if (search.hasBest) {
      double bx = search.bestX;
      double by = search.bestY;
      return new Result(
          new Translation2d(bx, by),
          false,
          classifyLimiter(
              desiredX,
              desiredY,
              bx,
              by,
              cx,
              cy,
              cr,
              diskCount,
              moduleCount,
              ceiling,
              limits.maxSpeed()));
    }
    double stepBack = Math.min(speed, Math.min(limits.friction(), limits.braking()) * dt);
    return new Result(
        new Translation2d(prevX - normalX * stepBack, prevY - normalY * stepBack),
        true,
        LimitingFactor.INFEASIBLE);
  }

  /**
   * Adds each moving module's motor half-plane and, with {@code steer}, its two steering
   * half-planes, from index {@code start}; returns the new disk count.
   */
  private static int addPlanes(
      int start,
      double prevX,
      double prevY,
      double previousOmega,
      double omega,
      double cosH,
      double sinH,
      DrivetrainLimits limits,
      double dt,
      Workspace workspace,
      boolean steer) {
    double[] cx = workspace.cx;
    double[] cy = workspace.cy;
    double[] cr = workspace.cr;
    int diskCount = start;
    for (int i = 0; i < limits.moduleCount(); i++) {
      // Force along the wheel's current direction d is at most the motor at its current speed:
      // v·d <= (previous + ...)·d + motor·dt, a half-plane, here a disk too large to bend.
      double ex = limits.leverX(i, cosH, sinH);
      double ey = limits.leverY(i, cosH, sinH);
      double wheelX = prevX + previousOmega * ex;
      double wheelY = prevY + previousOmega * ey;
      double wheel = Math.hypot(wheelX, wheelY);
      if (wheel < 1e-3) {
        continue;
      }
      double dx = wheelX / wheel;
      double dy = wheelY / wheel;
      double edge = cx[1 + i] * dx + cy[1 + i] * dy + limits.moduleMotor(wheel) * dt;
      cx[diskCount] = dx * (edge - HALF_PLANE_RADIUS);
      cy[diskCount] = dy * (edge - HALF_PLANE_RADIUS);
      cr[diskCount++] = HALF_PLANE_RADIUS;
      // Steering: n·(v + omega·e) <= 0 for both edges of the wheel's cone.
      if (steer && limits.steerCone(wheelX, wheelY, previousOmega, dt, workspace.cone)) {
        for (int side = 0; side < 4; side += 2) {
          double nx = workspace.cone[side];
          double ny = workspace.cone[side + 1];
          double norm = Math.hypot(nx, ny);
          double plane = -omega * (nx * ex + ny * ey) / norm;
          cx[diskCount] = nx / norm * (plane - HALF_PLANE_RADIUS);
          cy[diskCount] = ny / norm * (plane - HALF_PLANE_RADIUS);
          cr[diskCount++] = HALF_PLANE_RADIUS;
        }
      }
    }
    return diskCount;
  }

  private static LimitingFactor classifyLimiter(
      double desiredX,
      double desiredY,
      double candX,
      double candY,
      double[] cx,
      double[] cy,
      double[] cr,
      int diskCount,
      int moduleCount,
      double ceiling,
      double maxSpeed) {
    if (Math.hypot(desiredX - candX, desiredY - candY) <= 1e-6) {
      return LimitingFactor.NONE;
    }
    for (int i = 1 + moduleCount; i < 1 + 2 * moduleCount; i++) {
      if (excess(cx[i], cy[i], cr[i], desiredX, desiredY) > 1e-5
          && Math.abs(excess(cx[i], cy[i], cr[i], candX, candY)) < 1e-4) {
        return LimitingFactor.MODULE_SPEED;
      }
    }
    if (excess(cx[0], cy[0], cr[0], desiredX, desiredY) > 1e-5
        && Math.abs(excess(cx[0], cy[0], cr[0], candX, candY)) < 1e-4) {
      return ceiling < maxSpeed - 1e-6
          ? LimitingFactor.MOTOR_ACCELERATION
          : LimitingFactor.TOP_SPEED;
    }
    for (int i = 1 + 2 * moduleCount; i < diskCount; i++) {
      if (Math.abs(excess(cx[i], cy[i], cr[i], candX, candY)) < 1e-4) {
        return LimitingFactor.MOTOR_ACCELERATION;
      }
    }
    return LimitingFactor.VECTOR_SLEW_LIMIT;
  }

  private static double excess(double cx, double cy, double cr, double px, double py) {
    return Math.hypot(cx - px, cy - py) - cr;
  }

  private static void intersect(
      double ax, double ay, double ar, double bx, double by, double br, Search search) {
    double dx = bx - ax;
    double dy = by - ay;
    double distance = Math.hypot(dx, dy);
    if (distance < EPSILON || distance > ar + br || distance < Math.abs(ar - br)) {
      return;
    }
    double along = (distance * distance + ar * ar - br * br) / (2.0 * distance);
    double ux = dx / distance;
    double uy = dy / distance;
    double mx = ax + ux * along;
    double my = ay + uy * along;
    double halfChord = Math.sqrt(Math.max(0.0, ar * ar - along * along));
    double sx = -uy * halfChord;
    double sy = ux * halfChord;
    search.consider(mx + sx, my + sy);
    search.consider(mx - sx, my - sy);
  }

  private static boolean solve(
      Search search,
      double desiredX,
      double desiredY,
      double normalX,
      double normalY,
      double floor,
      double speed,
      double[] cx,
      double[] cy,
      double[] cr,
      int diskCount) {
    search.reset(desiredX, desiredY, cx, cy, cr, diskCount, normalX, normalY, floor);
    search.consider(desiredX, desiredY);
    if (search.hasBest) {
      return true;
    }
    if (speed > 1e-6) {
      double shift = floor - (desiredX * normalX + desiredY * normalY);
      search.consider(desiredX + normalX * shift, desiredY + normalY * shift);
    }
    for (int i = 0; i < diskCount; i++) {
      double dx = desiredX - cx[i];
      double dy = desiredY - cy[i];
      double norm = Math.hypot(dx, dy);
      if (norm < EPSILON) {
        search.consider(cx[i] + cr[i], cy[i]);
      } else {
        double scale = cr[i] / norm;
        search.consider(cx[i] + dx * scale, cy[i] + dy * scale);
      }
      if (cr[i] < EPSILON) {
        search.consider(cx[i], cy[i]);
      }
      if (speed > 1e-6) {
        double offset = floor - (cx[i] * normalX + cy[i] * normalY);
        if (Math.abs(offset) <= cr[i]) {
          double mx = cx[i] + normalX * offset;
          double my = cy[i] + normalY * offset;
          double halfChord = Math.sqrt(Math.max(0.0, cr[i] * cr[i] - offset * offset));
          double sx = -normalY * halfChord;
          double sy = normalX * halfChord;
          search.consider(mx + sx, my + sy);
          search.consider(mx - sx, my - sy);
        }
      }
      double desired = Math.hypot(desiredX, desiredY);
      if (desired > EPSILON) {
        // Where the desired direction leaves this disk: the same heading, at a feasible speed.
        double ux = desiredX / desired;
        double uy = desiredY / desired;
        double along = ux * cx[i] + uy * cy[i];
        double root = along * along - cx[i] * cx[i] - cy[i] * cy[i] + cr[i] * cr[i];
        if (root >= 0) {
          for (double t : new double[] {along - Math.sqrt(root), along + Math.sqrt(root)}) {
            if (t > 0) {
              search.consider(ux * t, uy * t);
            }
          }
        }
      }
      for (int j = 0; j < i; j++) {
        intersect(cx[i], cy[i], cr[i], cx[j], cy[j], cr[j], search);
      }
    }
    return search.hasBest;
  }

  private VectorLimiter() {}
}
