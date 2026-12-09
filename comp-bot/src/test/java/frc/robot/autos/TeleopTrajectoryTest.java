package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.TickResult.VelocityStep;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import edu.wpi.first.wpilibj.simulation.DriverStationSim;
import frc.robot.config.CompAutoField;
import frc.robot.swerve.SwerveState;
import java.util.ArrayDeque;
import java.util.Queue;
import org.junit.jupiter.api.Test;

final class TeleopTrajectoryTest {
  // Package-private in frc.robot.swerve, so compare by name.
  private static final String INTERPOLATED = "InterpolatedTrajectoryRequest";

  private static Pose2d ahead(Pose2d pose, double meters) {
    return new Pose2d(pose.getX() + meters, pose.getY(), pose.getRotation());
  }

  private static void disable() {
    DriverStationSim.setEnabled(false);
    DriverStationSim.notifyNewData();
  }

  private static Object field(Object target, String name) {
    return readField(target, name);
  }

  private static Object readField(Object target, String name) {
    try {
      var f = target.getClass().getDeclaredField(name);
      f.setAccessible(true);
      return f.get(target);
    } catch (ReflectiveOperationException e) {
      throw new LinkageError(e.getMessage(), e);
    }
  }

  private static String requestName(SwerveRequest request) {
    return request == null ? "" : request.getClass().getSimpleName();
  }

  private static void teleopEnabled() {
    DriverStationSim.setDsAttached(true);
    DriverStationSim.setAutonomous(false);
    DriverStationSim.setEnabled(true);
    DriverStationSim.notifyNewData();
  }

  private static void writeField(Object target, String name, Object value) {
    try {
      var f = target.getClass().getDeclaredField(name);
      f.setAccessible(true);
      f.set(target, value);
    } catch (ReflectiveOperationException e) {
      throw new LinkageError(e.getMessage(), e);
    }
  }

  @Test
  void movingRobotIsPlannedFromWhereItWillBeWhenThePlanIsReady() {
    Queue<Runnable> tasks = new ArrayDeque<>();
    double[] time = {0.0};
    var planner = TestRobot.trailblazer(() -> time[0], tasks::add);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    var start = TrailblazerTrenchAuto.START;
    var moving = new ChassisSpeeds(1.5, 0.0, 0.0);

    // 1.5 m/s is 3 cm a loop, more than a plan allows: it is planned from one loop ahead.
    planner.plan(segment, Alliance.Blue, start, moving);
    tasks.poll().run();
    time[0] += 0.02;
    var nextLoop = ahead(start, 0.03);
    assertThat(planner.isReady(segment, Alliance.Blue, nextLoop)).isTrue();
    planner.plan(segment, Alliance.Blue, nextLoop, moving);
    assertThat(tasks).isEmpty();
  }

  @Test
  void slowPlansAreLedByHowLongTheLastOneTook() {
    Queue<Runnable> tasks = new ArrayDeque<>();
    double[] time = {0.0};
    var planner = TestRobot.trailblazer(() -> time[0], tasks::add);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    var start = TrailblazerTrenchAuto.START;
    var moving = new ChassisSpeeds(1.5, 0.0, 0.0);

    // The first plan takes three loops, so the robot has passed where it was planned from.
    planner.plan(segment, Alliance.Blue, start, moving);
    tasks.poll().run();
    time[0] += 0.06;
    var late = ahead(start, 0.09);
    assertThat(planner.isReady(segment, Alliance.Blue, late)).isFalse();

    // The next one is planned three loops ahead, and is ready where the robot gets to.
    planner.plan(segment, Alliance.Blue, late, moving);
    tasks.poll().run();
    time[0] += 0.06;
    assertThat(planner.isReady(segment, Alliance.Blue, ahead(late, 0.09))).isTrue();
  }

  @Test
  void stalePlanIsNotUsedAndIsPlannedAgainFromCurrentPose() {
    Queue<Runnable> tasks = new ArrayDeque<>();
    var planner = TestRobot.trailblazer(() -> 0, tasks::add);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    var segments = ImmutableList.of(segment);
    Pose2d start = TrailblazerTrenchAuto.START;
    Pose2d moved = CompAutoField.offset(start, -0.4, 0.0);

    planner.plan(segment, Alliance.Blue, start);
    assertThat(tasks).hasSize(1);
    assertThat(planner.isReady(segment, Alliance.Blue, start)).isFalse();
    tasks.poll().run();
    assertThat(planner.isReady(segment, Alliance.Blue, start)).isTrue();
    planner.plan(segment, Alliance.Blue, start);
    assertThat(tasks).isEmpty();

    // Robot moved: the finished plan is stale and must not be used.
    assertThat(planner.isReady(segment, Alliance.Blue, moved)).isFalse();
    planner.plan(segment, Alliance.Blue, moved);
    assertThat(planner.isPlanning(segments)).isTrue();
    tasks.poll().run();
    assertThat(planner.isReady(segment, Alliance.Blue, moved)).isTrue();
  }

  @Test
  void stoppingBeforeDrivingContinuesFromMeasuredSpeed() {
    double[] time = {10.0};
    var planner = TestRobot.trailblazer(() -> time[0]);
    var start = TrailblazerTrenchAuto.START;
    var moving = new ChassisSpeeds(-2.0, 0.0, 0.0);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    planner.plan(segment, Alliance.Blue, start);
    assertThat(planner.isReady(segment, Alliance.Blue, start)).isTrue();

    // Run the segment from rest so the follower has a previous command near zero.
    planner.drive(segment, Alliance.Blue);
    planner.update(start, new ChassisSpeeds());
    time[0] += 0.02;

    planner.stop();
    planner.drive(segment, Alliance.Blue);
    var fromMotion = planner.update(start, moving).commandedFieldSpeeds();

    time[0] += 0.02;
    planner.stop();
    planner.drive(segment, Alliance.Blue);
    var fromRest = planner.update(start, new ChassisSpeeds()).commandedFieldSpeeds();

    assertThat(fromMotion.vxMetersPerSecond).isLessThan(-1.5);
    assertThat(Math.abs(fromRest.vxMetersPerSecond)).isLessThan(0.5);
  }

  @Test
  void teleopTrajectoryStateUsesInterpolatedRequestAndManualIsUnchanged() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    var swerve = TestRobot.robotManager().swerve;
    // The simulated swerve is shared across tests and ignores step sequences it has already seen.
    var interpolated = field(swerve, "interpolatedTrajectory");
    long savedSequence = (long) readField(interpolated, "lastSequence");
    writeField(interpolated, "lastSequence", Long.MIN_VALUE);
    teleopEnabled();
    try {
      swerve.trajectoryRequest();
      var command = new ChassisSpeeds(1.0, 0.0, 0.0);
      swerve.setTrajectoryCommand(
          command, new VelocityStep(new ChassisSpeeds(0.5, 0, 0), 0.02, 1.0, 1));
      swerve.periodic();
      assertThat(swerve.getState()).isEqualTo(SwerveState.TRAJECTORY);
      assertThat(requestName(swerve.lastAppliedRequest())).isEqualTo(INTERPOLATED);
      assertThat(swerve.getRequestedSpeeds()).isEqualTo(command);

      // No velocity step: same direct trajectory request autonomous uses.
      swerve.setTrajectoryCommand(command, new VelocityStep(command, 0));
      swerve.periodic();
      assertThat(swerve.lastAppliedRequest()).isInstanceOf(SwerveRequest.FieldCentric.class);
      assertThat(((SwerveRequest.FieldCentric) swerve.lastAppliedRequest()).ForwardPerspective)
          .isEqualTo(ForwardPerspectiveValue.BlueAlliance);

      // Back to driver control: operator-perspective manual or bump-assist snaps, as before.
      swerve.setTrajectoryCommand(
          command, new VelocityStep(new ChassisSpeeds(0.5, 0, 0), 0.02, 1.1, 2));
      swerve.normalDriveRequest();
      swerve.periodic();
      assertThat(swerve.getState()).isEqualTo(SwerveState.MANUAL);
      var manual = swerve.lastAppliedRequest();
      assertThat(requestName(manual)).isNotEqualTo(INTERPOLATED);
      if (manual instanceof SwerveRequest.FieldCentric fieldCentric) {
        assertThat(fieldCentric.ForwardPerspective)
            .isEqualTo(ForwardPerspectiveValue.OperatorPerspective);
      } else {
        assertThat(manual).isInstanceOf(SwerveRequest.FieldCentricFacingAngle.class);
      }
    } finally {
      swerve.normalDriveRequest();
      swerve.clearTrajectoryCommand();
      writeField(interpolated, "lastSequence", savedSequence);
      disable();
    }
  }
}
