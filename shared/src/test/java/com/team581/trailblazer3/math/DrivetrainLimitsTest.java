package com.team581.trailblazer3.math;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.preview.ModuleAudit;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import org.junit.jupiter.api.Test;

/** Hand-worked checks of the per-module limits and the closed-form intervals built from them. */
final class DrivetrainLimitsTest {
  private static final double DT = 0.02;
  private static final DrivetrainLimits LIMITS =
      DrivetrainLimits.derive(TrailblazerConfig.COMP_BOT, DT, AutoSegment.Limits.ROBOT_MAXIMUM);

  /** Largest chassis speed along (ux, uy) at heading 0 that keeps every wheel at its limit. */
  private static double fastestChassisSpeed(double ux, double uy, double omega) {
    double[] range = {0, Double.POSITIVE_INFINITY};
    for (int i = 0; i < LIMITS.moduleCount(); i++) {
      double ex = LIMITS.leverX(i, 1, 0);
      double ey = LIMITS.leverY(i, 1, 0);
      DrivetrainLimits.within(ux, uy, omega * ex, omega * ey, LIMITS.maxWheelSpeed(), range);
    }
    return range[1];
  }

  private static boolean insideCone(double[] cone, double x, double y) {
    return cone[0] * x + cone[1] * y <= 1e-12 && cone[2] * x + cone[3] * y <= 1e-12;
  }

  @Test
  void belowSolvesTheHalfLine() {
    double[] range = {Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY};
    DrivetrainLimits.below(2, 1, 5, range);
    DrivetrainLimits.below(-1, 0, 3, range);
    assertEquals(-3, range[0], 1e-12);
    assertEquals(2, range[1], 1e-12);
    DrivetrainLimits.below(0, 6, 5, range);
    assertThat(range[0]).isGreaterThan(range[1]);
  }

  @Test
  void leverIsTheModulePositionTurnedAQuarterAndThenByTheHeading() {
    for (int i = 0; i < LIMITS.moduleCount(); i++) {
      // At heading 0, e = perp(r) = (-y, x); at heading 90°, e = perp(R·r) = (-x, -y).
      double ex = LIMITS.leverX(i, 1, 0);
      double ey = LIMITS.leverY(i, 1, 0);
      double tx = LIMITS.leverX(i, 0, 1);
      double ty = LIMITS.leverY(i, 0, 1);
      assertEquals(-ey, tx, 1e-12);
      assertEquals(ex, ty, 1e-12);
    }
  }

  @Test
  void motorForceFadesToZeroAtFreeSpeed() {
    assertThat(LIMITS.moduleMotor(0)).isGreaterThan(LIMITS.moduleMotor(LIMITS.maxWheelSpeed()));
    assertThat(LIMITS.moduleMotor(LIMITS.maxWheelSpeed())).isPositive();
    assertEquals(LIMITS.moduleMotor(1), LIMITS.moduleMotor(-1), 1e-12);
  }

  @Test
  void pureRotationIsLimitedByTheFarthestModule() {
    double fastest = LIMITS.maxWheelSpeed() / LIMITS.moduleRadius();
    var spin = new ChassisSpeeds(0, 0, fastest * 0.99);
    var tooFast = new ChassisSpeeds(0, 0, fastest * 1.01);
    assertThat(ModuleAudit.check(LIMITS, spin, spin, 0, DT)).isNull();
    assertThat(ModuleAudit.check(LIMITS, tooFast, tooFast, 0, DT).limit()).isEqualTo("speed");

    // A turn that speeds up leaves less traction to brake with, whichever way the robot moves.
    double[] scratch = new double[2];
    assertEquals(LIMITS.friction(), LIMITS.tractionAlong(1, 0, 0, 1, 0, scratch), 1e-9);
    double along = LIMITS.tractionAlong(1, 0, 10, 1, 0, scratch);
    assertThat(along)
        .isBetween(
            LIMITS.friction() - LIMITS.inertiaShare() * 10 * LIMITS.moduleRadius(),
            LIMITS.friction());
    assertEquals(along, LIMITS.tractionAlong(-1, 0, 10, 1, 0, scratch), 1e-9);
  }

  @Test
  void pureTranslationLoadsEveryModuleTheSame() {
    double top = LIMITS.maxWheelSpeed();
    var still = new ChassisSpeeds();
    // Speed: every wheel moves at the chassis speed, so the chassis may reach the wheel limit.
    var atTop = new ChassisSpeeds(top, 0, 0);
    var pastTop = new ChassisSpeeds(top * 1.01, 0, 0);
    assertThat(ModuleAudit.check(LIMITS, atTop, atTop, 0, DT)).isNull();
    assertThat(ModuleAudit.check(LIMITS, pastTop, pastTop, 0, DT).limit()).isEqualTo("speed");
    // Traction: one step of friction·dt from rest fits, a little more does not.
    double step = LIMITS.friction() * DT;
    assertThat(ModuleAudit.check(LIMITS, still, new ChassisSpeeds(0, step * 0.99, 0), 0, DT))
        .isNull();
    assertThat(
            ModuleAudit.check(LIMITS, still, new ChassisSpeeds(0, step * 1.01, 0), 0, DT).limit())
        .isEqualTo("traction");
  }

  @Test
  void steerConeAllowsOneLoopOfSteeringEitherWay() {
    double[] cone = new double[4];
    assertThat(LIMITS.steerCone(0.01, 0, 0, DT, cone)).isFalse();
    assertThat(LIMITS.steerCone(1, 0, 0, DT, cone)).isTrue();
    double step = LIMITS.steerRate() * DT;
    for (double sign : new double[] {-1, 1}) {
      assertThat(insideCone(cone, Math.cos(sign * step * 0.95), Math.sin(sign * step * 0.95)))
          .isTrue();
      assertThat(insideCone(cone, Math.cos(sign * step * 1.05), Math.sin(sign * step * 1.05)))
          .isFalse();
    }
  }

  @Test
  void turningWhileDrivingDependsOnTheDirectionOfTravel() {
    // The fastest wheel is |v + ω·e| at its worst module. Along an axis and along the diagonal
    // through a module the worst lever lines up differently, so the speed left differs.
    double omega = 4;
    double alongAxis = fastestChassisSpeed(1, 0, omega);
    double alongDiagonal = fastestChassisSpeed(Math.sqrt(0.5), Math.sqrt(0.5), omega);
    double r = LIMITS.moduleRadius();
    for (double speed : new double[] {alongAxis, alongDiagonal}) {
      assertThat(speed).isBetween(LIMITS.maxWheelSpeed() - omega * r, LIMITS.maxWheelSpeed());
    }
    assertThat(Math.abs(alongAxis - alongDiagonal)).isGreaterThan(0.01);
  }

  @Test
  void withinSolvesTheDiskForTheScalar() {
    double[] range = {Double.NEGATIVE_INFINITY, Double.POSITIVE_INFINITY};
    // |(1, 0)·t + (-2, 0)| <= 1 → t in [1, 3].
    DrivetrainLimits.within(1, 0, -2, 0, 1, range);
    assertEquals(1, range[0], 1e-12);
    assertEquals(3, range[1], 1e-12);
    // |(0, 2)·t + (0.6, 0)| <= 1 → 4t² <= 0.64 → t in [-0.4, 0.4], intersected with [1, 3]: empty.
    DrivetrainLimits.within(0, 2, 0.6, 0, 1, range);
    assertThat(range[0]).isGreaterThan(range[1]);
  }
}
