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
import com.team581.trailblazer3.math.HeadingPlanner;
import com.team581.trailblazer3.math.HeadingSchedule;
import com.team581.trailblazer3.math.PathBuilder;
import com.team581.trailblazer3.preview.ModuleAudit;
import com.team581.trailblazer3.preview.PreviewRunner;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.geometry.Transform2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.math.system.plant.DCMotor;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import java.util.Random;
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
      planner.activate(segment, null);
    }

    void step() {
      var previousSpeed = speed;
      var result = planner.update(time, pose, speed);
      assertNotEquals("KEEPOUT_VIOLATION", result.diagnostic());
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

  private static Pose2d pose(double x, double y, double degrees) {
    return new Pose2d(x, y, Rotation2d.fromDegrees(degrees));
  }

  @Test
  void adjacentFilletsFitToleranceAndShareTangentAndCurvature() {
    var goals =
        Trailblazer.segment("adjacent-fillets")
            .through(1, 0)
            .within(0.30)
            .through(1, 0.20)
            .within(0.30)
            .stopAt(pose(2, 0.20, 0))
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

  @Test
  void clearanceGatedTurnDelaysRotationUntilClearAndLogsKeepoutViolation() {
    var robot =
        new Robot(
            55.0,
            4.5,
            0.048,
            6.12,
            15.0,
            ImmutableList.of(
                new Translation2d(0.28, 0.24),
                new Translation2d(0.28, -0.24),
                new Translation2d(-0.28, 0.24),
                new Translation2d(-0.28, -0.24)),
            DCMotor.getKrakenX60Foc(1),
            DCMotor.getKrakenX44Foc(1),
            80,
            0.18);
    var clearance =
        new FieldClearance(
            new FieldGeometry(16.5, 8.2, Symmetry.ROTATIONAL_180),
            0.40,
            0.40,
            0.04,
            ImmutableList.of());

    double[] time = {0.0};
    var validPlanner =
        new Follower(new TrailblazerConfig(robot, new Carpet(4.5, 2.5, 0.04, 8, 0.4)), 0.02);
    validPlanner.activate(
        Trailblazer.segment("auto-delayed-turn").stopAt(pose(2, 3, 0)).counterClockwise().build(),
        clearance);
    Pose2d currentPose = pose(2.0, 0.50, 180);
    ChassisSpeeds currentSpeeds = new ChassisSpeeds();
    for (int i = 0; i < 300 && !validPlanner.atGoal(); i++) {
      var res = validPlanner.update(time[0], currentPose, currentSpeeds);
      assertNotEquals("KEEPOUT_VIOLATION", res.diagnostic());
      currentSpeeds = res.commandedFieldSpeeds();
      if (i == 0) {
        assertEquals(0.0, currentSpeeds.omegaRadiansPerSecond);
      }
      assertThat(clearance.clearance(currentPose)).isGreaterThanOrEqualTo(0.04 - 1e-3);
      currentPose =
          new Pose2d(
              currentPose.getX() + currentSpeeds.vxMetersPerSecond * 0.02,
              currentPose.getY() + currentSpeeds.vyMetersPerSecond * 0.02,
              currentPose
                  .getRotation()
                  .plus(Rotation2d.fromRadians(currentSpeeds.omegaRadiansPerSecond * 0.02)));
      time[0] += 0.02;
    }
    assertThat(validPlanner.atGoal()).isTrue();
    assertEquals(1.0, currentPose.getRotation().getCos(), 1e-2);

    time[0] = 0.0;
    var parallelPlanner =
        new Follower(new TrailblazerConfig(robot, new Carpet(4.5, 2.5, 0.04, 8, 0.4)), 0.02);
    parallelPlanner.activate(
        Trailblazer.segment("parallel-turn").stopAt(pose(5.0, 0.50, 0)).counterClockwise().build(),
        clearance);
    Pose2d parallelPose = pose(2.0, 0.50, 180);
    ChassisSpeeds parallelSpeeds = new ChassisSpeeds();
    boolean sawKeepoutWarning = false;
    for (int i = 0; i < 40; i++) {
      var tick = parallelPlanner.update(time[0], parallelPose, parallelSpeeds);
      assertEquals(RuntimeStatus.RUNNING, tick.status());
      if ("KEEPOUT_VIOLATION".equals(tick.diagnostic())) {
        sawKeepoutWarning = true;
      }
      parallelSpeeds = tick.commandedFieldSpeeds();
      parallelPose =
          new Pose2d(
              parallelPose.getX() + parallelSpeeds.vxMetersPerSecond * 0.02,
              parallelPose.getY() + parallelSpeeds.vyMetersPerSecond * 0.02,
              parallelPose
                  .getRotation()
                  .plus(Rotation2d.fromRadians(parallelSpeeds.omegaRadiansPerSecond * 0.02)));
      time[0] += 0.02;
    }
    assertThat(sawKeepoutWarning).isTrue();
  }

  @Test
  void closedLoopSegmentStartingAndEndingAtSamePoseDrivesFullLoop() {
    var sim = new Simulation(0.020);
    Pose2d loopOrigin = pose(1.0, 1.0, 40.0);
    sim.pose = loopOrigin;
    sim.activate(
        Trailblazer.segment("closed-loop")
            .through(3.0, 1.0)
            .face(0)
            .through(pose(4.0, 2.5, 90))
            .mark(Marker.INTERMEDIATE)
            .through(2.0, 2.5)
            .face(180)
            .stopAt(loopOrigin)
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
            .through(pose(2.0, 0.0, 0.0))
            .within(0.25)
            .headingTolerance(15)
            .through(pose(3.2, -1.1, -60.0))
            .within(0.30)
            .headingTolerance(10)
            .through(pose(3.2, -2.2, -100.0))
            .within(0.55)
            .headingTolerance(14)
            .stopAt(pose(2.5, -2.8, -160.0))
            .build();
    var builtPath =
        PathBuilder.build(
            Translation2d.kZero,
            segment.goals(),
            Math.min(calibration.maxBrakingDeceleration(), calibration.frictionLimit()));
    double[] jitterPattern = {0.035, 0.052, 0.041, 0.068, 0.032, 0.048, 0.145, 0.055, 0.038, 0.163};

    double[] time = {0.0};
    var planner = new Follower(config, nominalDt);
    planner.activate(segment, null);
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
  void faceHubAimsRearShooterOnBothAlliancesAndSettlesAtStop() {
    var field =
        new FieldGeometry(
            FieldUtil.FIELD_LENGTH_X, FieldUtil.FIELD_WIDTH_Y, Symmetry.ROTATIONAL_180);
    var blueSegment =
        Trailblazer.segment("face-hub-stop")
            .stopAt(new Translation2d(3.35, 2.58))
            .faceHub()
            .build();
    for (var alliance : Alliance.values()) {
      var sim = new Simulation(0.020);
      Pose2d start = pose(4.65, 2.58, 180.0);
      sim.pose = alliance == Alliance.Blue ? start : field.flipPose(start);
      sim.activate(blueSegment.forAlliance(alliance, field));
      sim.untilGoal();
      Translation2d hub =
          alliance == Alliance.Blue
              ? FieldUtil.BLUE_HUB_TRANSLATION
              : FieldUtil.HUB_POSE.redPose().getTranslation();
      Rotation2d expectedHeading =
          hub.minus(sim.pose.getTranslation()).getAngle().plus(Rotation2d.k180deg);
      assertEquals(0.0, sim.pose.getRotation().minus(expectedHeading).getDegrees(), 2.5);
    }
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
              .through(corner)
              .within(0.25)
              .stopAt(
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
            .finishThrough(new Translation2d(1.5, 0), 0.8)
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
            .through(0.50, 0)
            .face(180)
            .waitForHeading()
            .mark(Marker.INTERMEDIATE)
            .stopAt(pose(1.50, 0, 180))
            .build();
    assertEquals(HeadingPlan.GatePolicy.HARD, segment.goals().get(0).heading().gate());
    sim.activate(segment);
    sim.step();
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isFalse();
    sim.untilGoal();
    assertThat(sim.planner.passedMarker(Marker.INTERMEDIATE)).isTrue();
  }

  @Test
  void headingControllersUseTheRobotsEmpiricalGains() {
    var robot = PreviewRunner.robotProfile("581").config().robot();
    var goals =
        Trailblazer.segment("heading-gains")
            .through(pose(1, 0, 0))
            .headingTolerance(5)
            .stopAt(pose(2, 0, 0))
            .build()
            .goals();
    var path = PathBuilder.build(Translation2d.kZero, goals, 3);
    var schedule = HeadingSchedule.build(path, goals, 0, 0, null).get(0);
    var measured = new Pose2d(0.5, 0, Rotation2d.fromRadians(-0.01));
    for (var calibration :
        ImmutableList.of(
            new Carpet(5, 3, 0.04, 0, 0),
            new Carpet(5, 3, 0.04, 2, 0),
            new Carpet(5, 3, 0.04, 0, 0.2))) {
      var limits =
          DrivetrainLimits.derive(
              new TrailblazerConfig(robot, calibration), 0.02, AutoSegment.Limits.ROBOT_MAXIMUM);
      var spatial = HeadingPlanner.track(schedule, 0.5, 0, 0, measured, -0.1, 0, limits, 0.02);
      if (calibration.headingP() == 0 && calibration.headingD() == 0) {
        assertEquals(0, spatial.command(), 1e-12);
      } else {
        assertThat(spatial.command()).isPositive();
      }
      var heading =
          HeadingPlanner.step(
              new HeadingPlanner.State(0, 0),
              0,
              0,
              measured.getRotation().getRadians(),
              0,
              0,
              0,
              0,
              limits,
              0.02);
      if (calibration.headingP() == 0) {
        assertEquals(0, heading.command(), 1e-12);
      } else {
        assertThat(heading.command()).isPositive();
      }
    }
  }

  @Test
  void headingToleranceSlowsOnlyTheApproachWhenTheTurnNeedsMoreTime() {
    var rotating = new Simulation(0.02);
    var straight = new Simulation(0.02);
    rotating.activate(
        Trailblazer.segment("short-turn")
            .maxAngularSpeed(100)
            .maxAngularAcceleration(180)
            .through(pose(1.2, 0, 170))
            .within(0.2)
            .headingTolerance(8)
            .stopAt(pose(4, 0, 170))
            .build());
    straight.activate(
        Trailblazer.segment("straight")
            .maxAngularSpeed(100)
            .maxAngularAcceleration(180)
            .through(1.2, 0)
            .within(0.2)
            .stopAt(pose(4, 0, 0))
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
            .through(pose(3, 0, 20))
            .within(0.2)
            .reachHeadingBefore(0.5)
            .headingTolerance(toleranceDegrees)
            .through(pose(4, 0, 35))
            .within(0.2)
            .headingTolerance(toleranceDegrees)
            .stopAt(pose(6, 0, 35))
            .build());
    straight.activate(
        Trailblazer.segment("straight")
            .maxSpeed(1.5)
            .maxAcceleration(1)
            .through(3, 0)
            .within(0.2)
            .through(4, 0)
            .within(0.2)
            .stopAt(pose(6, 0, 0))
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
                  .through(-1, 0)
                  .within(within)
                  .stopAt(pose(-0.127, 0, 180))
                  .build(),
              null);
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
          assertThat(farSide).isLessThan(0.005);
        }
      }
    }
  }

  @Test
  void launchesAtBothEndsOfSupportedLoopRangeAndCancelStopsOutput() {
    for (double dt : new double[] {0.004, 0.020}) {
      var sim = new Simulation(dt);
      sim.activate(Trailblazer.segment("straight").stopAt(0.6, 0, 0).build());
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

  /**
   * A segment that starts with the wheels across the path holds its references while they turn,
   * then drives as if launched aligned: it arrives one alignment time later, with no catch-up.
   */
  @Test
  void launchWaitsForWheelsTurnedAcrossThePath() {
    double dt = 0.02;
    var config = TrailblazerConfig.COMP_BOT;
    double steerRate =
        DrivetrainLimits.derive(config, dt, AutoSegment.Limits.ROBOT_MAXIMUM).steerRate();
    double[] finish = new double[2];
    int[] creeping = new int[2];
    double[][] angles = {{0, Math.PI, 0.01, -0.01}, {Math.PI / 2, -Math.PI / 2, 1.5, 1.6}};
    for (int run = 0; run < 2; run++) {
      var follower = new Follower(config, dt);
      follower.activate(Trailblazer.segment("launch").stopAt(pose(2, 0, 0)).build(), null);
      var pose = Pose2d.kZero;
      var speed = new ChassisSpeeds();
      double time = 0;
      for (; time < 6 && !follower.atGoal(); time += dt) {
        var command = follower.update(time, pose, speed, angles[run]).commandedFieldSpeeds();
        if (Math.abs(command.vxMetersPerSecond - DrivetrainLimits.STEER_DEADBAND) < 1e-12
            && command.vyMetersPerSecond == 0
            && command.omegaRadiansPerSecond == 0) {
          creeping[run]++;
        }
        speed = command;
        pose = pose.plus(new Transform2d(speed.vxMetersPerSecond * dt, 0, Rotation2d.kZero));
      }
      assertThat(follower.atGoal()).isTrue();
      finish[run] = time;
    }
    double wait = (Math.PI / 2) / steerRate;
    assertThat(creeping[0]).isEqualTo(0);
    assertEquals(Math.ceil(wait / dt), creeping[1], 1);
    assertEquals(finish[0] + wait, finish[1], 2 * dt + 0.02);
  }

  @Test
  void marksLatestGoalAndPreservesPoseConfiguration() {
    var builder = Trailblazer.segment("configure-pose");
    assertThatThrownBy(() -> builder.mark(Marker.FINISH)).isInstanceOf(IllegalStateException.class);

    var waypoint = pose(2, 1, 90);
    var secondWaypoint = pose(3, 1, 60);
    var heading = HeadingPlan.to(Rotation2d.k180deg).withOffset(-0.25);
    var segment =
        builder
            .through(waypoint)
            .mark(Marker.FINISH)
            .mark(Marker.INTERMEDIATE)
            .through(secondWaypoint)
            .within(0.4)
            .face(180)
            .reachHeadingBefore(0.25)
            .stopAt(pose(4, 1, 0))
            .build();

    assertThat(segment.goals().get(0))
        .isEqualTo(Goal.through(waypoint).withMarker(Marker.INTERMEDIATE));
    assertThat(segment.goals().get(1))
        .isEqualTo(Goal.through(secondWaypoint).withWithin(0.4).withHeading(heading));
  }

  @Test
  void multiCornerSweepExitsFilletsWithoutInfeasibleChatter() {
    var sim = new Simulation(0.020, new Carpet(4.0, 1.6, 0.070, 8, 0.4));
    sim.pose = pose(1.0, 1.0, 90.0);
    sim.activate(
        Trailblazer.segment("sweep")
            .through(3.0, 1.0)
            .within(0.35)
            .face(90)
            .through(4.5, 2.5)
            .within(0.35)
            .face(60)
            .through(3.5, 3.8)
            .within(0.35)
            .face(180)
            .through(2.0, 3.5)
            .within(0.35)
            .face(180)
            .stopAt(pose(0.8, 2.5, 180))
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
    sim.activate(Trailblazer.segment("recover").stopAt(2.0, 0.0, 0.0).build());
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
  void pathBuilderClampsCornerFilletNearKeepout() {
    var field = new FieldGeometry(12.0, 7.0, Symmetry.ROTATIONAL_180);
    var keepout =
        ImmutableList.of(
            new Translation2d(2.0, 0.0),
            new Translation2d(4.0, 0.0),
            new Translation2d(4.0, 1.2),
            new Translation2d(2.0, 1.2));
    var clearance = new FieldClearance(field, 0.30, 0.30, 0.05, ImmutableList.of(keepout));
    var segment =
        Trailblazer.segment("corner-clamp")
            .through(3.0, 1.8)
            .within(1.5)
            .face(0.0)
            .stopAt(6.0, 0.0, 0.0)
            .build();
    var built = PathBuilder.build(new Translation2d(0.0, 0.0), segment.goals(), 3.0, clearance);
    assertThat(built.warnings().contains("CORNER_FILLET_CLAMPED goal-0"))
        .withFailMessage(built.warnings().toString())
        .isTrue();
    var filletMid = built.sample(built.anchors().get(0)).position();
    assertThat(clearance.clearance(filletMid.getX(), filletMid.getY(), 1.0, 0.0))
        .isGreaterThanOrEqualTo(clearance.margin() - 1e-2);
  }

  @Test
  void publishesTheVelocityAndIntervalUsedToLimitEachStep() {
    var follower = new Simulation(0.020).planner;
    follower.activate(Trailblazer.segment("velocity-step").stopAt(3, 0, 0).build(), null);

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
            .through(pose(2.5, 0, 90))
            .within(0.2)
            .headingTolerance(5)
            .stopAt(pose(4, 0, 90))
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
            .through(2.0, 0.0)
            .within(0.30)
            .mark(Marker.INTERMEDIATE)
            .stopAt(pose(5.0, 0.0, 0.0))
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
  void resumesSmoothlyAfterMissedLoopTicks() {
    var sim = new Simulation(0.020);
    sim.activate(Trailblazer.segment("straight").stopAt(pose(2, 0, 0)).build());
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
            .through(pose(6.5, 0.5, 90.0))
            .within(0.25)
            .headingTolerance(15)
            .through(pose(7.7, 2.0, 80.0))
            .within(0.30)
            .headingTolerance(10)
            .stopAt(pose(7.7, 3.5, 120.0))
            .mark(Marker.FINISH)
            .build(),
        null);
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
            .through(1.0, 0.0)
            .within(0.30)
            .stopAt(pose(1.0, 1.0, 0))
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
          Trailblazer.segment("perturbation").stopAt(pose(4, 0, 0)).mark(Marker.FINISH).build());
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
        Trailblazer.segment("stop-pocket")
            .through(4.65, 2.57)
            .face(180.0)
            .stopAt(targetPose)
            .build());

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
    var plan = Trailblazer.segment("turn").stopAt(pose(0, 0, 90)).clockwise().build();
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
