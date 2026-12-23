package com.team581.trailblazer3.math;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;

import com.team581.trailblazer3.TrailblazerConfig;
import com.team581.trailblazer3.TrailblazerConfig.Carpet;
import org.junit.jupiter.api.Test;

final class HeadingControllerTest {
  private static final double DT = 0.02;
  private static final DrivetrainLimits LIMITS =
      DrivetrainLimits.derive(TrailblazerConfig.COMP_BOT, DT);

  /** A catch-up turn ends at the target, at rest, without passing its limits on the way. */
  @Test
  void aCatchUpTurnEndsAtRestWithinItsLimits() {
    var turn = new CatchUpTurn();
    double[][] starts = {{2, 0}, {-2, 0}, {0.1, 3}, {-0.1, 3}, {1, -12}, {0, 5}, {0.001, 0}};
    for (var start : starts) {
      turn.start(start[0], start[1], 6, 20);
      assertEquals(start[0], turn.angle(), 1e-9);
      assertEquals(start[1], turn.rate(), 1e-9);
      double angle = start[0];
      double rate = start[1];
      double step = 1e-3;
      for (double time = step; time < 5; time += step) {
        turn.sample(time);
        assertThat(Math.abs(turn.rate())).isLessThanOrEqualTo(Math.max(6, Math.abs(start[1])));
        assertThat(Math.abs(turn.rate() - rate)).isLessThanOrEqualTo(20 * step + 1e-9);
        assertEquals(angle + (rate + turn.rate()) / 2 * step, turn.angle(), 1e-4);
        angle = turn.angle();
        rate = turn.rate();
      }
      assertEquals(0, angle, 1e-9);
      assertEquals(0, rate, 1e-9);
    }
  }

  @Test
  void aSmoothTargetIsTrackedAndAJumpIsCaughtUpWith() {
    var controller = new HeadingController();
    controller.startFrom(0, 0);
    for (int i = 0; i < 50; i++) {
      double angle = 0.5 * i * DT * i * DT;
      controller.advance(angle, i * DT, 1, 6, 20, DT);
      assertEquals(angle, controller.angle(), 1e-9);
    }
    double before = controller.angle();
    controller.advance(2, 0, 0, 6, 20, DT);
    assertThat(controller.catchingUp()).isTrue();
    assertThat(Math.abs(controller.angle() - before)).isLessThan(0.1);
    for (int i = 0; i < 100; i++) {
      controller.advance(2, 0, 0, 6, 20, DT);
    }
    assertEquals(2, controller.angle(), 1e-9);
  }

  @Test
  void aTurnStillUnderWayIsReportedAhead() {
    var controller = new HeadingController();
    controller.startFrom(1, 0);
    controller.advance(0, 0, 0, 6, 20, DT);
    controller.sampleAhead(0.1, false);
    assertThat(controller.aheadRate()).isNegative();
    controller.sampleAhead(5, false);
    assertEquals(0, controller.aheadRate());
    assertEquals(0, controller.aheadAcceleration());
  }

  @Test
  void feedbackUsesTheRobotsTunedGains() {
    for (var gains : new double[][] {{0, 0}, {2, 0}, {0, 0.2}}) {
      var limits =
          DrivetrainLimits.derive(
              new TrailblazerConfig(
                  TrailblazerConfig.COMP_BOT.robot(), new Carpet(5, 3, 0.04, gains[0], gains[1])),
              DT);
      var controller = new HeadingController();
      controller.startFrom(0, 0);
      controller.advance(0, 0, 0, 6, 20, DT);
      double command = controller.command(-0.05, -0.1, 0, 0, 0, 0, limits, DT);
      assertEquals(0.05 * gains[0] + 0.1 * gains[1], command, 1e-9);
    }
  }
}
