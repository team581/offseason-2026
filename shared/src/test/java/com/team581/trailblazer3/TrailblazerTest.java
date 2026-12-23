package com.team581.trailblazer3;

import static org.assertj.core.api.Assertions.assertThat;
import static org.assertj.core.api.Assertions.assertThatThrownBy;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.TrailblazerConfig.Carpet;
import com.team581.trailblazer3.TrailblazerConfig.Robot;
import com.team581.trailblazer3.field.FieldClearance;
import com.team581.trailblazer3.field.FieldGeometry;
import com.team581.trailblazer3.field.FieldGeometry.Symmetry;
import com.team581.trailblazer3.math.DrivetrainLimits;
import com.team581.trailblazer3.math.Follower;
import com.team581.trailblazer3.math.HeadingSchedule;
import com.team581.trailblazer3.math.PathBuilder;
import com.team581.trailblazer3.preview.ModuleAudit;
import com.team581.trailblazer3.preview.PreviewRunner;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.ArrayList;
import java.util.List;
import java.util.Random;
import java.util.function.UnaryOperator;
import org.jspecify.annotations.Nullable;
import org.junit.jupiter.api.Test;

final class TrailblazerTest {
  private enum Marker {
    INTERMEDIATE,
    FINISH
  }

  private static final class Simulation {
    double time;
    final double dt;
    Pose2d pose = Pose2d.kZero;
    ChassisSpeeds speed = new ChassisSpeeds();
    final double maxAccel;
    final Follower planner;
    final DrivetrainLimits limits;
    @Nullable Rotation2d headingOverride;
    final List<String> diagnostics = new ArrayList<>();

    Simulation(double dt) {
      this(dt, new Carpet(5, 3, 0.040, 8, 0.4));
    }

    Simulation(double dt, Carpet carpet) {
      this.dt = dt;
      this.maxAccel = carpet.frictionLimit();
      var robot =
          new Robot(
              45,
              4,
              0.047,
              6.2,
              12,
              ImmutableList.of(
                  new Translation2d(0.31, 0.24),
                  new Translation2d(0.31, -0.24),
                  new Translation2d(-0.31, 0.24),
                  new Translation2d(-0.31, -0.24)),
              DCMotor.getKrakenX60Foc(1),
              DCMotor.getKrakenX44Foc(1),
              80,
              0.20);
      planner = new Follower(new TrailblazerConfig(robot, carpet), dt);
      limits =
          DrivetrainLimits.derive(
              new TrailblazerConfig(robot, carpet), dt, AutoSegment.Limits.ROBOT_MAXIMUM);
    }

    void activate(AutoSegment segment) {
      planner.activate(segment);
    }

    void step() {
      var previousSpeed = speed;
      var result = planner.update(time, pose, speed, headingOverride);
      if (!result.diagnostic().isEmpty()) {
        diagnostics.add(result.diagnostic());
      }
      // Every step fits each module's speed, traction, motor, and steering limits.
      assertThat(ModuleAudit.check(limits, result, pose.getRotation().getRadians())).isNull();
      speed = result.commandedFieldSpeeds();
      if (result.status() == RuntimeStatus.RUNNING) {
        assertThat(
                Math.hypot(
                    speed.vxMetersPerSecond - previousSpeed.vxMetersPerSecond,
                    speed.vyMetersPerSecond - previousSpeed.vyMetersPerSecond))
            .isLessThanOrEqualTo(maxAccel * dt + 1e-8);
      }
      pose =
          new Pose2d(
              pose.getX() + speed.vxMetersPerSecond * dt,
              pose.getY() + speed.vyMetersPerSecond * dt,
              pose.getRotation().plus(Rotation2d.fromRadians(speed.omegaRadiansPerSecond * dt)));
      time += dt;
    }

    void untilGoal() {
      double deadline = time + 8;
      while (!planner.atGoal() && time < deadline) {
        step();
      }
      assertThat(planner.atGoal())
          .withFailMessage(() -> "Planner missed stop at " + pose + ": " + planner.lastResult())
          .isTrue();
    }
  }

  private static void assertRejected(UnaryOperator<AutoSegment.Builder> points, String message) {
    assertThatThrownBy(() -> points.apply(Trailblazer.segment("bad")).build())
        .isInstanceOf(IllegalStateException.class)
        .hasMessageContaining(message);
  }

  private static Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void adjacentFilletsFitToleranceAndShareTangentAndCurvature() {
    var goals =
        Trailblazer.segment("adjacent-fillets")
            .point(1, 0)
            .within(0.30)
            .point(1, 0.20)
            .within(0.30)
            .point(pose(2, 0.20, 0))
            .build()
            .goals();
    var path = PathBuilder.build(Translation2d.kZero, goals, 3);
    // line, spiral-arc-spiral, line, spiral-arc-spiral, line
    assertEquals(9, path.pieces().size());
    for (int i = 0; i < 2; i++) {
      var anchor = path.sample(path.anchors().get(i));
      assertThat(anchor.position().getDistance(goals.get(i).pose().getTranslation()))
          .isLessThanOrEqualTo(0.25);
      assertEquals(
          path.anchors().get(i),
          path.project(anchor.position(), 0, path.length()).progress(),
          1e-9);
    }
    for (int i = 1; i < path.pieces().size(); i++) {
      var before = path.pieces().get(i - 1);
      var after = path.pieces().get(i);
      var end = before.sample(before.end());
      var start = after.sample(after.start());
      assertEquals(0, end.position().getDistance(start.position()), 1e-9);
      assertEquals(0, end.tangent().getDistance(start.tangent()), 1e-8);
      assertEquals(end.curvature(), start.curvature(), 1e-9);
    }
  }

  /** The headings an aim replaces must not take up any of the robot's speed or turning. */
  @Test
  void aimingIgnoresTheHeadingsItReplaces() {
    var straight = new Simulation(0.020);
    var turning = new Simulation(0.020);
    straight.activate(Trailblazer.segment("no-turn").point(pose(3, 0.5, 0)).build());
    turning.activate(
        Trailblazer.segment("big-turn").point(1.5, 0.25, 170).point(pose(3, 0.5, -90)).build());
    // The path bends nowhere, so only the abandoned headings differ.
    for (int i = 0; i < 100; i++) {
      var aim = Rotation2d.fromDegrees(60 + 0.8 * i);
      straight.headingOverride = aim;
      turning.headingOverride = aim;
      straight.step();
      turning.step();
      var expected = straight.planner.lastResult().commandedFieldSpeeds();
      var actual = turning.planner.lastResult().commandedFieldSpeeds();
      assertEquals(expected.vxMetersPerSecond, actual.vxMetersPerSecond, 1e-6);
      assertEquals(expected.vyMetersPerSecond, actual.vyMetersPerSecond, 1e-6);
      assertEquals(expected.omegaRadiansPerSecond, actual.omegaRadiansPerSecond, 1e-6);
    }
  }

  @Test
  void aTurnThatIsAlreadyDoneDoesNotSpinAllTheWayAround() {
    for (double start : new double[] {90, 91, 89}) {
      for (var direction : HeadingPlan.TurnDirection.values()) {
        assertThat(
                Math.abs(
                    HeadingSchedule.turnDelta(
                        Math.toRadians(start), Math.toRadians(90), direction)))
            .isLessThan(Math.toRadians(1.5));
      }
    }
    assertEquals(
        Math.toRadians(-350),
        HeadingSchedule.turnDelta(0, Math.toRadians(10), HeadingPlan.TurnDirection.CW),
        1e-9);
  }

  @Test
  void clearedHeadingOverrideReturnsToPlannedHeadings() {
    var sim = new Simulation(0.020);
    sim.headingOverride = Rotation2d.fromDegrees(-120);
    sim.activate(Trailblazer.segment("override-cleared").point(pose(3, 0, 30)).build());
    for (int i = 0; i < 25; i++) {
      sim.step();
    }
    assertThat(Math.abs(sim.pose.getRotation().getDegrees() - 30)).isGreaterThan(5);
    sim.headingOverride = null;
    sim.untilGoal();
    assertEquals(30.0, sim.pose.getRotation().getDegrees(), 2.5);
  }

  @Test
  void closedLoopSegmentStartingAndEndingAtSamePoseDrivesFullLoop() {
    var sim = new Simulation(0.020);
    Pose2d loopOrigin = pose(1.0, 1.0, 40.0);
    sim.pose = loopOrigin;
    sim.activate(
        Trailblazer.segment("closed-loop")
            .point(3.0, 1.0, 0)
            .point(pose(4.0, 2.5, 90))
            .mark(Marker.INTERMEDIATE)
            .point(2.0, 2.5, 180)
            .point(loopOrigin)
            .mark(Marker.FINISH)
            .build());

    double maxProgress = 0;
    double deadline = sim.time + 12.0;
    while (!sim.planner.atGoal() && sim.time < deadline) {
      sim.step();
      var res = sim.planner.lastResult();
      assertThat(res.infeasible())
          .withFailMessage(() -> "Unexpected infeasible at progress=" + res.progress())
          .isFalse();
      maxProgress = Math.max(maxProgress, res.progress());
    }
    assertThat(sim.planner.atGoal()).isTrue();
    assertThat(maxProgress > 4.0)
        .withFailMessage("Closed loop aborted early at maxProgress=%s", maxProgress)
        .isTrue();
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isTrue();
    assertThat(sim.planner.passedMarker(Marker.FINISH)).isTrue();
    assertEquals(1.0, sim.pose.getX(), 0.05);
    assertEquals(1.0, sim.pose.getY(), 0.05);
  }

  @Test
  void curvedSegmentTracksWithoutRelatchingUnderSlowJitteryLoops() {
    var config = PreviewRunner.robotProfile("581").config();
    var calibration = config.carpet();
    double nominalDt = 0.020;
    var segment =
        Trailblazer.segment("jitter-curve")
            .point(pose(2.0, 0.0, 0.0))
            .within(0.25)
            .headingTolerance(15)
            .point(pose(3.2, -1.1, -60.0))
            .within(0.30)
            .headingTolerance(10)
            .point(pose(3.2, -2.2, -100.0))
            .within(0.55)
            .headingTolerance(14)
            .point(pose(2.5, -2.8, -160.0))
            .build();
    var builtPath =
        PathBuilder.build(
            Translation2d.kZero,
            segment.goals(),
            Math.min(calibration.maxBrakingDeceleration(), calibration.frictionLimit()));
    double[] jitterPattern = {0.035, 0.052, 0.041, 0.068, 0.032, 0.048, 0.145, 0.055, 0.038, 0.163};

    double[] time = {0.0};
    var planner = new Follower(config, nominalDt);
    planner.activate(segment);
    Pose2d pose = Pose2d.kZero;
    ChassisSpeeds measured = new ChassisSpeeds();
    ChassisSpeeds command = new ChassisSpeeds();
    double maxCrossTrack = 0.0;
    int stepIdx = 0;
    double lag = calibration.driveResponseLagSeconds();
    double subStep = 0.004;
    while (!planner.atGoal() && time[0] < 10.0) {
      var res = planner.update(time[0], pose, measured);
      assertNotEquals("MISSED_TICK_RECOVERY", res.diagnostic());
      command = res.commandedFieldSpeeds();
      double stepDt = jitterPattern[stepIdx % jitterPattern.length];
      int subSteps = Math.max(1, (int) Math.round(stepDt / subStep));
      double h = stepDt / subSteps;
      double alpha = 1.0 - Math.exp(-h / lag);
      for (int s = 0; s < subSteps; s++) {
        measured =
            new ChassisSpeeds(
                measured.vxMetersPerSecond
                    + alpha * (command.vxMetersPerSecond - measured.vxMetersPerSecond),
                measured.vyMetersPerSecond
                    + alpha * (command.vyMetersPerSecond - measured.vyMetersPerSecond),
                measured.omegaRadiansPerSecond
                    + alpha * (command.omegaRadiansPerSecond - measured.omegaRadiansPerSecond));
        pose =
            new Pose2d(
                pose.getX() + measured.vxMetersPerSecond * h,
                pose.getY() + measured.vyMetersPerSecond * h,
                pose.getRotation()
                    .plus(Rotation2d.fromRadians(measured.omegaRadiansPerSecond * h)));
      }
      double ct = builtPath.project(pose.getTranslation(), 0.0, builtPath.length()).distance();
      maxCrossTrack = Math.max(maxCrossTrack, ct);
      time[0] += stepDt;
      stepIdx++;
    }
    assertThat(planner.atGoal()).isTrue();
    assertThat(maxCrossTrack).isLessThan(0.35);
    assertEquals(2.5, pose.getX(), 0.05);
    assertEquals(-2.8, pose.getY(), 0.05);
  }

  @Test
  void fieldClearanceRejectsFootprintOverlap() {
    var field = new FieldGeometry(12, 7, Symmetry.ROTATIONAL_180);
    var keepout =
        ImmutableList.of(
            new Translation2d(4, 3),
            new Translation2d(5, 3),
            new Translation2d(5, 4),
            new Translation2d(4, 4));
    var clearance = new FieldClearance(field, 0.40, 0.35, 0.06, ImmutableList.of(keepout));
    assertThat(clearance.clearance(pose(3, 3.5, 0))).isGreaterThan(0.06);
    assertThat(clearance.clearance(pose(3.7, 3.5, 0))).isNegative();
  }

  @Test
  void filletIsCurvatureContinuousAndKeepsItsCornerDeviation() {
    for (double degrees : new double[] {10, 45, 90, 130}) {
      double turn = Math.toRadians(degrees);
      var corner = new Translation2d(20, 0);
      var goals =
          Trailblazer.segment("fillet-" + degrees)
              .point(corner)
              .within(0.25)
              .point(
                  new Pose2d(
                      corner.plus(new Translation2d(20, new Rotation2d(turn))), Rotation2d.kZero))
              .build()
              .goals();
      var path = PathBuilder.build(Translation2d.kZero, goals, 3);
      double peak = 0;
      double previous = path.curvatureAt(0);
      for (double s = 0; s <= path.length(); s += 0.001) {
        double curvature = path.curvatureAt(s);
        peak = Math.max(peak, Math.abs(curvature));
        assertThat(Math.abs(curvature - previous)).isLessThan(0.05);
        previous = curvature;
      }
      assertEquals(0, path.curvatureAt(0), 1e-12);
      assertEquals(0, path.curvatureAt(path.length()), 1e-12);
      var middle = path.sample(path.anchors().get(0));
      assertThat(Math.abs(middle.curvature())).isGreaterThanOrEqualTo(peak);
      assertEquals(0.20, middle.position().getDistance(corner), 1e-9);
      assertEquals(turn / 2, middle.tangent().getAngle().getRadians(), 1e-9);
      for (double s = 0; s <= path.length(); s += 0.05) {
        var sample = path.sample(s);
        var nudged = sample.position().plus(sample.normal().times(0.03));
        assertEquals(s, path.project(nudged, 0, path.length()).progress(), 1e-7);
      }
    }
  }

  @Test
  void finishThroughKeepsMovingAfterMarkerAndStopsOnOverrun() {
    var sim = new Simulation(0.020);
    // The builder has no overrun option; build the 1.5 m overrun finish directly.
    var builderFinish =
        Trailblazer.segment("finish-through")
            .point(new Translation2d(1.5, 0))
            .endSpeed(0.8)
            .mark(Marker.FINISH)
            .build()
            .goals()
            .get(0);
    var finish =
        new Goal(
            builderFinish.pose(),
            builderFinish.passType(),
            builderFinish.withinMeters(),
            builderFinish.passSpeed(),
            1.5,
            builderFinish.finishTolerance(),
            builderFinish.marker(),
            builderFinish.heading());
    sim.activate(
        new AutoSegment(
            "finish-through", AutoSegment.Limits.ROBOT_MAXIMUM, ImmutableList.of(finish)));
    sim.untilGoal();
    assertThat(sim.planner.passedMarker(Marker.FINISH)).isTrue();
    assertThat(sim.speed.vxMetersPerSecond).isGreaterThan(0.60);
    while (sim.time < 7) {
      sim.step();
    }
    assertEquals(3, sim.pose.getX(), 0.03);
    assertEquals(0, sim.speed.vxMetersPerSecond, 0.03);
  }

  @Test
  void hardGateBlocksMarkerUntilHeadingReady() {
    var sim = new Simulation(0.020);
    var segment =
        Trailblazer.segment("gate")
            .point(0.50, 0, 180)
            .waitForHeading()
            .mark(Marker.INTERMEDIATE)
            .point(pose(1.50, 0, 180))
            .build();
    assertEquals(HeadingPlan.GatePolicy.HARD, segment.goals().get(0).heading().gate());
    sim.activate(segment);
    sim.step();
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isFalse();
    sim.untilGoal();
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isTrue();
  }

  @Test
  void headingOverrideReplacesPlannedHeadingsAndStopsFacingIt() {
    var segment =
        Trailblazer.segment("override")
            .point(1.5, 0, 90)
            .within(0.30)
            .point(pose(3, 0.5, 0))
            .build();
    var sim = new Simulation(0.020);
    sim.headingOverride = Rotation2d.fromDegrees(150);
    sim.activate(segment);
    sim.untilGoal();
    assertEquals(0.0, sim.pose.getRotation().minus(sim.headingOverride).getDegrees(), 2.5);
    // The through point's planned 90° is skipped, so it is never reported as missed.
    assertThat(sim.diagnostics).doesNotContain("HEADING_TOLERANCE_MISS");
  }

  @Test
  void headingToleranceSlowsOnlyTheApproachWhenTheTurnNeedsMoreTime() {
    var rotating = new Simulation(0.02);
    var straight = new Simulation(0.02);
    rotating.activate(
        Trailblazer.segment("short-turn")
            .maxAngularSpeed(100)
            .maxAngularAcceleration(180)
            .point(pose(1.2, 0, 170))
            .within(0.2)
            .headingTolerance(8)
            .point(pose(4, 0, 170))
            .build());
    straight.activate(
        Trailblazer.segment("straight")
            .maxAngularSpeed(100)
            .maxAngularAcceleration(180)
            .point(1.2, 0)
            .within(0.2)
            .point(pose(4, 0, 0))
            .build());

    double peakBeforeAnchor = 0;
    while (rotating.planner.headingArrivals().isEmpty() && rotating.time < 6) {
      rotating.step();
      straight.step();
      assertThat(rotating.planner.lastResult().infeasible()).isFalse();
      peakBeforeAnchor = Math.max(peakBeforeAnchor, rotating.speed.vxMetersPerSecond);
    }
    assertThat(rotating.planner.headingArrivals())
        .hasSize(1)
        .allMatch(Follower.HeadingArrival::withinTolerance);
    assertThat(straight.pose.getX()).isGreaterThan(rotating.pose.getX() + 0.25);
    double peakAfterAnchor = 0;
    while (rotating.pose.getX() < 3 && rotating.time < 6) {
      rotating.step();
      peakAfterAnchor = Math.max(peakAfterAnchor, rotating.speed.vxMetersPerSecond);
    }
    assertThat(peakAfterAnchor).isGreaterThan(peakBeforeAnchor + 0.25);
  }

  @Test
  void headingToleranceUsesShiftedAnchorWithoutSlowingFeasibleTranslation() {
    var rotating = new Simulation(0.02);
    var straight = new Simulation(0.02);
    double toleranceDegrees = 6;
    rotating.activate(
        Trailblazer.segment("heading-band")
            .maxSpeed(1.5)
            .maxAcceleration(1)
            .point(pose(3, 0, 20))
            .within(0.2)
            .reachHeadingBefore(0.5)
            .headingTolerance(toleranceDegrees)
            .point(pose(4, 0, 35))
            .within(0.2)
            .headingTolerance(toleranceDegrees)
            .point(pose(6, 0, 35))
            .build());
    straight.activate(
        Trailblazer.segment("straight")
            .maxSpeed(1.5)
            .maxAcceleration(1)
            .point(3, 0)
            .within(0.2)
            .point(4, 0)
            .within(0.2)
            .point(pose(6, 0, 0))
            .build());

    while (rotating.pose.getX() < 4.05 && rotating.time < 6) {
      rotating.step();
      straight.step();
      assertEquals(
          straight.speed.vxMetersPerSecond,
          rotating.speed.vxMetersPerSecond,
          1e-8,
          rotating.pose + " at " + rotating.time + ": " + rotating.planner.lastResult());
      if (rotating.planner.lastResult().progress() >= 2.5 && rotating.pose.getX() < 3) {
        assertThat(rotating.planner.headingArrivals()).hasSize(1);
      }
    }
    assertThat(rotating.planner.headingArrivals())
        .hasSize(2)
        .allMatch(Follower.HeadingArrival::withinTolerance);
  }

  /**
   * An auto align style approach: through a point in front of the target, then straight in. With a
   * lagging drive (like the preview's), the robot must come out of the corner on the final line
   * instead of swinging past it to the far side.
   */
  @Test
  void laggedDriveDoesNotSwingWideOutOfACorner() {
    var configs =
        ImmutableList.of(
            TrailblazerConfig.COMP_BOT,
            TrailblazerConfig.OFFSEASON_BOT,
            TrailblazerConfig.NEW_MEMBER_BOT);
    double dt = 0.02;
    double[][] starts = {{-4, -2, 0}, {-3, 1.5, 90}, {-2.5, -2.5, 180}, {-1.8, -1.2, 180}};
    for (var config : configs) {
      double response = -Math.expm1(-dt / config.carpet().driveResponseLagSeconds());
      for (double within : new double[] {0.10, 0.25}) {
        for (var start : starts) {
          var follower = new Follower(config, dt);
          follower.activate(
              Trailblazer.segment("swing")
                  .point(-1, 0)
                  .within(within)
                  .point(pose(-0.127, 0, 180))
                  .build());
          var pose = pose(start[0], start[1], start[2]);
          var speed = new ChassisSpeeds();
          double farSide = 0;
          for (double time = 0; time < 8 && !follower.atGoal(); time += dt) {
            var command = follower.update(time, pose, speed).commandedFieldSpeeds();
            speed = speed.plus(command.minus(speed).times(response));
            pose =
                new Pose2d(
                    pose.getX() + speed.vxMetersPerSecond * dt,
                    pose.getY() + speed.vyMetersPerSecond * dt,
                    pose.getRotation()
                        .plus(Rotation2d.fromRadians(speed.omegaRadiansPerSecond * dt)));
            if (pose.getX() > -1) {
              farSide = Math.max(farSide, -Math.signum(start[1]) * pose.getY());
            }
          }
          assertThat(follower.atGoal()).isTrue();
          assertThat(farSide).isLessThan(0.006);
        }
      }
    }
  }

  @Test
  void launchesAtBothEndsOfSupportedLoopRangeAndCancelStopsOutput() {
    for (double dt : new double[] {0.004, 0.020}) {
      var sim = new Simulation(dt);
      sim.activate(Trailblazer.segment("straight").point(0.6, 0, 0).build());
      sim.step();
      assertThat(sim.speed.vxMetersPerSecond).isPositive();
      sim.planner.cancel();
      var idle = sim.planner.update(sim.time, sim.pose, sim.speed);
      assertEquals(RuntimeStatus.IDLE, idle.status());
      assertEquals(0.0, idle.commandedFieldSpeeds().vxMetersPerSecond);
      assertEquals(0.0, idle.commandedFieldSpeeds().vyMetersPerSecond);
      assertEquals(0.0, idle.commandedFieldSpeeds().omegaRadiansPerSecond);
    }
  }

  @Test
  void marksLatestGoalAndPreservesPoseConfiguration() {
    var builder = Trailblazer.segment("configure-pose");
    assertThatThrownBy(() -> builder.mark(Marker.FINISH)).isInstanceOf(IllegalStateException.class);

    var segment =
        builder
            .point(pose(2, 1, 90))
            .mark(Marker.FINISH)
            .mark(Marker.INTERMEDIATE)
            .point(3, 1, 180)
            .within(0.4)
            .reachHeadingBefore(0.25)
            .point(3.5, 1)
            .point(pose(4, 1, 0))
            .build();

    var first = segment.goals().get(0);
    assertThat(first.pose()).isEqualTo(pose(2, 1, 90));
    assertThat(first.passType()).isEqualTo(Goal.PassType.THROUGH);
    assertThat(first.marker()).isEqualTo(Marker.INTERMEDIATE);
    assertThat(first.heading()).isEqualTo(HeadingPlan.AT_POINT);
    var second = segment.goals().get(1);
    assertThat(second.withinMeters()).isEqualTo(0.4);
    assertThat(second.heading().offsetMeters()).isEqualTo(-0.25);
    assertThat(segment.goals().get(2)).isEqualTo(Goal.through(new Translation2d(3.5, 1)));
    assertThat(segment.goals().get(3)).isEqualTo(Goal.stop(pose(4, 1, 0)));
  }

  @Test
  void modifiersDoNotDependOnTheirOrder() {
    var forward =
        Trailblazer.segment("order")
            .point(1, 0, 90)
            .clockwise()
            .waitForHeading()
            .reachHeadingBefore(0.2)
            .headingTolerance(4)
            .within(0.1)
            .mark(Marker.INTERMEDIATE)
            .point(2, 0, 0)
            .counterClockwise()
            .build();
    var backward =
        Trailblazer.segment("order")
            .point(1, 0, 90)
            .mark(Marker.INTERMEDIATE)
            .within(0.1)
            .headingTolerance(4)
            .reachHeadingBefore(0.2)
            .waitForHeading()
            .clockwise()
            .point(2, 0, 0)
            .counterClockwise()
            .build();
    assertThat(backward).isEqualTo(forward);
  }

  @Test
  void multiCornerSweepExitsFilletsWithoutInfeasibleChatter() {
    var sim = new Simulation(0.020, new Carpet(4.0, 1.6, 0.070, 8, 0.4));
    sim.pose = pose(1.0, 1.0, 90.0);
    sim.activate(
        Trailblazer.segment("sweep")
            .point(3.0, 1.0, 90)
            .within(0.35)
            .point(4.5, 2.5, 60)
            .within(0.35)
            .point(3.5, 3.8, 180)
            .within(0.35)
            .point(2.0, 3.5, 180)
            .within(0.35)
            .point(pose(0.8, 2.5, 180))
            .build());

    double deadline = sim.time + 12.0;
    while (!sim.planner.atGoal() && sim.time < deadline) {
      sim.step();
      var res = sim.planner.lastResult();
      assertThat(res.infeasible())
          .withFailMessage(() -> "Corner exit triggered infeasible at progress=" + res.progress())
          .isFalse();
    }
    assertThat(sim.planner.atGoal()).isTrue();
  }

  @Test
  void nonfiniteStateCommandsZeroAndRecoversNextTick() {
    var sim = new Simulation(0.020);
    sim.activate(Trailblazer.segment("recover").point(2.0, 0.0, 0.0).build());
    sim.step();
    assertThat(sim.speed.vxMetersPerSecond).isPositive();

    var bad =
        sim.planner.update(
            sim.time, new Pose2d(Double.NaN, 0.0, Rotation2d.kZero), new ChassisSpeeds());
    assertEquals(RuntimeStatus.RUNNING, bad.status());
    assertEquals("NONFINITE_STATE", bad.diagnostic());
    assertEquals(0.0, bad.commandedFieldSpeeds().vxMetersPerSecond);

    sim.time += sim.dt;
    sim.untilGoal();
    assertEquals(2.0, sim.pose.getX(), 0.05);
  }

  @Test
  void publishesTheVelocityAndIntervalUsedToLimitEachStep() {
    var follower = new Simulation(0.020).planner;
    follower.activate(Trailblazer.segment("velocity-step").point(3, 0, 0).build());

    var measuredSpeeds = new ChassisSpeeds(0.4, 0, 0);
    var first = follower.update(1, Pose2d.kZero, measuredSpeeds);
    assertEquals(0.4, first.velocityStep().startVx(), 1e-9);
    assertEquals(0.020, first.velocityStep().durationSeconds(), 1e-9);

    var second = follower.update(1.017, Pose2d.kZero, measuredSpeeds).velocityStep();
    assertEquals(first.commandedFieldSpeeds().vxMetersPerSecond, second.startVx(), 1e-9);
    assertEquals(0.017, second.durationSeconds(), 1e-9);

    var recovered = follower.update(1.3, Pose2d.kZero, measuredSpeeds).velocityStep();
    assertEquals(0.4, recovered.startVx(), 1e-9);
    assertEquals(0.020, recovered.durationSeconds(), 1e-9);

    follower.cancel();
    assertEquals(
        0, follower.update(1.32, Pose2d.kZero, measuredSpeeds).velocityStep().durationSeconds());
  }

  /**
   * A heading over progress never goes backward: pushed back mid-turn, the robot holds the heading
   * it had reached instead of unwinding toward the target for where it now is.
   */
  @Test
  void pushedBackMidTurnHoldsTheHeadingItReached() {
    var sim = new Simulation(0.02);
    sim.activate(
        Trailblazer.segment("turn-over-progress")
            .maxSpeed(0.8)
            .point(pose(2.5, 0, 90))
            .within(0.2)
            .headingTolerance(5)
            .point(pose(4, 0, 90))
            .build());
    while (sim.pose.getRotation().getDegrees() < 40 && sim.time < 6) {
      sim.step();
    }
    assertThat(sim.pose.getRotation().getDegrees()).isBetween(40.0, 80.0);
    double reached = sim.pose.getRotation().getDegrees();
    sim.pose = new Pose2d(sim.pose.getX() - 0.4, sim.pose.getY(), sim.pose.getRotation());
    double lowest = reached;
    for (int i = 0; i < 25; i++) {
      sim.step();
      lowest = Math.min(lowest, sim.pose.getRotation().getDegrees());
    }
    // Sampling at where the robot now is instead would unwind about 5° here.
    assertThat(lowest).isGreaterThan(reached - 1);
    sim.untilGoal();
    assertThat(sim.planner.atGoal()).isTrue();
    assertEquals(90, sim.pose.getRotation().getDegrees(), 3);
  }

  @Test
  void recoversWithoutRelatchWhenPushedOutsideCorridorPastThroughWaypoint() {
    var sim = new Simulation(0.020);
    sim.activate(
        Trailblazer.segment("off-corridor-recovery")
            .point(2.0, 0.0)
            .within(0.30)
            .mark(Marker.INTERMEDIATE)
            .point(pose(5.0, 0.0, 0.0))
            .mark(Marker.FINISH)
            .build());
    while (sim.pose.getX() < 1.6) {
      sim.step();
    }
    long generation = sim.planner.pathGeneration();
    sim.pose = pose(sim.pose.getX(), 0.65, sim.pose.getRotation().getDegrees());
    sim.step();
    assertEquals(generation, sim.planner.lastResult().geometryGeneration());
    assertNotEquals("RELATCH", sim.planner.lastResult().diagnostic());
    sim.untilGoal();
    assertEquals(generation, sim.planner.pathGeneration());
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isTrue();
    assertThat(sim.planner.passedMarker(Marker.FINISH)).isTrue();
    assertEquals(5.0, sim.pose.getX(), 0.05);
    assertEquals(0.0, sim.pose.getY(), 0.05);
  }

  @Test
  void rejectsExactReversalWithoutStop() {
    assertThatThrownBy(() ->
            PathBuilder.build(
                Translation2d.kZero,
                ImmutableList.of(Goal.through(new Translation2d(1, 0)), Goal.stop(Pose2d.kZero)),
                3))
        .isInstanceOf(IllegalArgumentException.class);
  }

  @Test
  void rejectsPointsThatDoNotSayWhatToDo() {
    var position = new Translation2d(1, 0);
    // A deleted endpoint can't silently turn the point before it into a stop.
    assertRejected(b -> b.point(2, 0, 0).point(position), "needs a heading");
    assertRejected(b -> b.point(position).clockwise().point(2, 0, 0), "give this point a heading");
    assertRejected(b -> b.point(1, 0, 0).endSpeed(1).point(2, 0, 0), "endSpeed only works");
    assertRejected(b -> b.point(1, 0, 0).within(0.2), "within only works");
    assertRejected(b -> b.point(1, 0, 0).headingTolerance(5), "headingTolerance only works");
    assertRejected(b -> b.point(1, 0, 0).endSpeed(1).waitForHeading(), "moving finish");
    for (double speed : new double[] {0, -1, Double.NaN, Double.POSITIVE_INFINITY}) {
      assertThatThrownBy(() -> Trailblazer.segment("bad").point(1, 0, 0).endSpeed(speed))
          .isInstanceOf(IllegalArgumentException.class);
    }
  }

  @Test
  void resumesSmoothlyAfterMissedLoopTicks() {
    var sim = new Simulation(0.020);
    sim.activate(Trailblazer.segment("straight").point(pose(2, 0, 0)).build());
    sim.step();
    long generation = sim.planner.lastResult().geometryGeneration();
    for (double delay : new double[] {0.263, 0.317, 0.276}) {
      sim.time += delay - sim.dt;
      sim.speed = new ChassisSpeeds();
      sim.step();
      var result = sim.planner.lastResult();
      assertEquals(RuntimeStatus.RUNNING, result.status());
      assertEquals("MISSED_TICK_RECOVERY", result.diagnostic());
      assertEquals(generation, result.geometryGeneration());
      assertThat(sim.speed.vxMetersPerSecond).isPositive();
      assertThat(sim.speed.vxMetersPerSecond).isLessThanOrEqualTo(5 * sim.dt + 1e-9);
      sim.step();
    }
    sim.untilGoal();
    assertEquals(2.0, sim.pose.getX(), 0.05);
  }

  @Test
  void rotationJumpAtHighSpeedRecoversHeadingWithoutStarvingCorneringTraction() {
    var config = PreviewRunner.robotProfile("581").config();
    double[] time = {0.0};
    double dt = 0.020;
    var planner = new Follower(config, dt);
    Pose2d pose = pose(4.4, 0.5, 90.0);
    ChassisSpeeds speed = new ChassisSpeeds();
    planner.activate(
        Trailblazer.segment("rotation-jump-recovery")
            .point(pose(6.5, 0.5, 90.0))
            .within(0.25)
            .headingTolerance(15)
            .point(pose(7.7, 2.0, 80.0))
            .within(0.30)
            .headingTolerance(10)
            .point(pose(7.7, 3.5, 120.0))
            .mark(Marker.FINISH)
            .build());
    boolean jumped = false;
    double minX = Double.POSITIVE_INFINITY;
    double maxX = Double.NEGATIVE_INFINITY;
    double omegaTwoTicksAfterJump = 0.0;
    int ticksSinceJump = 0;
    while (!planner.atGoal() && time[0] < 8.0) {
      if (!jumped && pose.getX() >= 6.4) {
        jumped = true;
        pose =
            new Pose2d(pose.getTranslation(), pose.getRotation().plus(Rotation2d.fromDegrees(60)));
      }
      var res = planner.update(time[0], pose, speed);
      speed = res.commandedFieldSpeeds();
      if (jumped) {
        ticksSinceJump++;
        if (ticksSinceJump == 2) {
          omegaTwoTicksAfterJump = speed.omegaRadiansPerSecond;
        }
        minX = Math.min(minX, pose.getX());
        maxX = Math.max(maxX, pose.getX());
      }
      pose =
          new Pose2d(
              pose.getX() + speed.vxMetersPerSecond * dt,
              pose.getY() + speed.vyMetersPerSecond * dt,
              pose.getRotation().plus(Rotation2d.fromRadians(speed.omegaRadiansPerSecond * dt)));
      time[0] += dt;
    }
    assertThat(jumped).isTrue();
    assertThat(omegaTwoTicksAfterJump).isLessThan(-0.10);
    assertThat(maxX).isLessThan(8.05);
    assertThat(minX).isGreaterThan(6.3);
    assertThat(planner.passedMarker(Marker.FINISH)).isTrue();
    assertEquals(7.7, pose.getX(), 0.05);
    assertEquals(3.5, pose.getY(), 0.05);
  }

  @Test
  void roundsCornerAndStopsWithinTolerance() {
    var sim = new Simulation(0.020);
    sim.activate(
        Trailblazer.segment("corner")
            .point(1.0, 0.0)
            .within(0.30)
            .point(pose(1.0, 1.0, 0))
            .mark(Marker.FINISH)
            .build());
    sim.untilGoal();
    assertThat(sim.planner.passedMarker(Marker.FINISH)).isTrue();
    assertEquals(1.0, sim.pose.getX(), 0.05);
    assertEquals(1.0, sim.pose.getY(), 0.05);
  }

  @Test
  void seededStartOffsetsAndLocalizationResetRecoverOnSyntheticRobot() {
    var random = new Random(581);
    for (int sample = 0; sample < 20; sample++) {
      var sim = new Simulation(random.nextDouble(0.004, 0.004 + 0.016));
      sim.pose =
          pose(
              random.nextDouble(0.16) - 0.08,
              random.nextDouble(0.16) - 0.08,
              random.nextDouble(10) - 5);
      sim.activate(
          Trailblazer.segment("perturbation").point(pose(4, 0, 0)).mark(Marker.FINISH).build());
      while (sim.time < 0.8) {
        sim.step();
      }
      sim.pose = pose(sim.pose.getX(), sim.pose.getY() + 0.25, sim.pose.getRotation().getDegrees());
      sim.step();
      assertEquals(1, sim.planner.lastResult().geometryGeneration());
      sim.untilGoal();
      assertThat(sim.planner.passedMarker(Marker.FINISH)).isTrue();
    }
  }

  @Test
  void stopPocketSettlesCleanlyUnderLaggedCoupledPlant() {
    var calibration = new Carpet(8.5, 6.0, 0.055, 8, 0.4);
    var sim = new Simulation(0.020, calibration);
    sim.pose = pose(6.0, 2.57, 180.0);
    var targetPose = pose(3.35, 2.57, -131.1);
    sim.activate(
        Trailblazer.segment("stop-pocket").point(4.65, 2.57, 180.0).point(targetPose).build());

    double alpha = sim.dt / 0.065;
    double prevCmdVx = 0.0;
    double prevCmdVy = 0.0;
    boolean inPocket = false;
    double latchedVxSign = 0.0;
    double latchedVySign = 0.0;
    double latchedOmegaSign = 0.0;
    int postPocketCommandReversals = 0;

    double deadline = sim.time + 8.0;
    while (!sim.planner.atGoal() && sim.time < deadline) {
      var res = sim.planner.update(sim.time, sim.pose, sim.speed);
      assertThat(res.infeasible())
          .withFailMessage(
              () -> "Stop pocket flagged infeasible at t=" + sim.time + " pose=" + sim.pose)
          .isFalse();

      var cmd = res.commandedFieldSpeeds();
      boolean insideHalfTolerance =
          sim.pose.getTranslation().getDistance(targetPose.getTranslation()) <= 0.015
              && Math.abs(sim.pose.getRotation().minus(targetPose.getRotation()).getDegrees())
                  <= 1.0;
      if (insideHalfTolerance) {
        inPocket = true;
      }
      if (inPocket && res.status() == RuntimeStatus.RUNNING) {
        double vxSign =
            Math.abs(cmd.vxMetersPerSecond) > 1e-4 ? Math.signum(cmd.vxMetersPerSecond) : 0.0;
        double vySign =
            Math.abs(cmd.vyMetersPerSecond) > 1e-4 ? Math.signum(cmd.vyMetersPerSecond) : 0.0;
        double omSign =
            Math.abs(cmd.omegaRadiansPerSecond) > 1e-4
                ? Math.signum(cmd.omegaRadiansPerSecond)
                : 0.0;
        if (vxSign != 0.0 && latchedVxSign != 0.0 && vxSign != latchedVxSign) {
          postPocketCommandReversals++;
        }
        if (vySign != 0.0 && latchedVySign != 0.0 && vySign != latchedVySign) {
          postPocketCommandReversals++;
        }
        if (omSign != 0.0 && latchedOmegaSign != 0.0 && omSign != latchedOmegaSign) {
          postPocketCommandReversals++;
        }
        if (vxSign != 0.0) {
          latchedVxSign = vxSign;
        }
        if (vySign != 0.0) {
          latchedVySign = vySign;
        }
        if (omSign != 0.0) {
          latchedOmegaSign = omSign;
        }
      }

      double coupleKick =
          (Math.abs(cmd.vxMetersPerSecond - prevCmdVx)
                  + Math.abs(cmd.vyMetersPerSecond - prevCmdVy))
              * (Math.hypot(cmd.vxMetersPerSecond, cmd.vyMetersPerSecond) > 1e-4 ? 0.12 : 0.0);
      double nextVx =
          sim.speed.vxMetersPerSecond
              + alpha * (cmd.vxMetersPerSecond - sim.speed.vxMetersPerSecond);
      double nextVy =
          sim.speed.vyMetersPerSecond
              + alpha * (cmd.vyMetersPerSecond - sim.speed.vyMetersPerSecond);
      double nextOmega =
          sim.speed.omegaRadiansPerSecond
              + alpha * (cmd.omegaRadiansPerSecond - sim.speed.omegaRadiansPerSecond)
              + Math.copySign(coupleKick, cmd.omegaRadiansPerSecond);
      prevCmdVx = cmd.vxMetersPerSecond;
      prevCmdVy = cmd.vyMetersPerSecond;

      sim.speed = new ChassisSpeeds(nextVx, nextVy, nextOmega);
      sim.pose =
          new Pose2d(
              sim.pose.getX() + sim.speed.vxMetersPerSecond * sim.dt,
              sim.pose.getY() + sim.speed.vyMetersPerSecond * sim.dt,
              sim.pose
                  .getRotation()
                  .plus(Rotation2d.fromRadians(sim.speed.omegaRadiansPerSecond * sim.dt)));
      sim.time += sim.dt;
    }

    assertThat(sim.planner.atGoal())
        .withFailMessage(() -> "Planner failed to settle at " + sim.pose)
        .isTrue();
    assertEquals(0, postPocketCommandReversals);
    assertThat(sim.pose.getTranslation().getDistance(targetPose.getTranslation()))
        .isLessThanOrEqualTo(0.03);
    assertThat(Math.abs(sim.pose.getRotation().minus(targetPose.getRotation()).getDegrees()))
        .isLessThanOrEqualTo(2.0);
  }

  @Test
  void turnsInPlaceAndMirrorsDirectedHeading() {
    var sim = new Simulation(0.020);
    var plan = Trailblazer.segment("turn").point(pose(0, 0, 90)).clockwise().build();
    assertEquals(HeadingPlan.TurnDirection.CW, plan.goals().get(0).heading().direction());
    var reflected = plan.forAlliance(Alliance.Red, new FieldGeometry(12, 7, Symmetry.MIRROR_X));
    assertEquals(HeadingPlan.TurnDirection.CCW, reflected.goals().get(0).heading().direction());
    sim.activate(plan);
    sim.step();
    assertThat(sim.speed.omegaRadiansPerSecond).isNegative();
    sim.untilGoal();
    assertEquals(90, sim.pose.getRotation().getDegrees(), 2);
  }
}
