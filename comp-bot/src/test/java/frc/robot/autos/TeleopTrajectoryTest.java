package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;

import com.ctre.phoenix6.swerve.SwerveRequest;
import com.ctre.phoenix6.swerve.SwerveRequest.ForwardPerspectiveValue;
import com.team581.trailblazer3.model.TickResult.VelocityStep;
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
  void activateFromMeasuredContinuesFromMeasuredSpeed() {
    double[] time = {10.0};
    var planner = TestTrailblazer.create(() -> time[0]);
    var start = TrailblazerTrenchAuto.START;
    var moving = new ChassisSpeeds(-2.0, 0.0, 0.0);
    var segment = CompAutoField.segment(TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT, Alliance.Blue);
    var prepared = planner.prepare(segment, CompAutoField.clearance(Alliance.Blue), start);

    // Run an earlier segment from rest so the follower has a previous command near zero.
    planner.activate(prepared);
    planner.update(time[0], start, new ChassisSpeeds());
    time[0] += 0.02;

    planner.activateFromMeasured(prepared);
    assertThat(prepared.acceptsStart(start)).isTrue();
    var fromMotion = planner.update(time[0], start, moving).commandedFieldSpeeds();

    time[0] += 0.02;
    planner.activateFromMeasured(prepared);
    var fromRest = planner.update(time[0], start, new ChassisSpeeds()).commandedFieldSpeeds();

    assertThat(fromMotion.vxMetersPerSecond).isLessThan(-1.5);
    assertThat(Math.abs(fromRest.vxMetersPerSecond)).isLessThan(0.5);
  }

  @Test
  void stalePreparationIsNotUsedAndIsPreparedAgainFromCurrentPose() {
    var planner = TestTrailblazer.create();
    Queue<Runnable> tasks = new ArrayDeque<>();
    var preparer = new SegmentPreparer(planner, Alliance.Blue, tasks::add);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    Pose2d start = TrailblazerTrenchAuto.START;
    Pose2d moved = CompAutoField.offset(start, -0.4, 0.0);

    assertThat(preparer.request(segment, start)).isTrue();
    assertThat(preparer.readyFrom(segment, start)).isEmpty();
    tasks.poll().run();
    assertThat(preparer.readyFrom(segment, start)).isPresent();
    assertThat(preparer.request(segment, start)).isFalse();

    // Robot moved: the finished preparation is stale and must not be used.
    assertThat(preparer.readyFrom(segment, moved)).isEmpty();
    assertThat(preparer.request(segment, moved)).isTrue();
    assertThat(preparer.hasPending()).isTrue();
    tasks.poll().run();
    var ready = preparer.readyFrom(segment, moved);
    assertThat(ready).isPresent();
    assertThat(ready.orElseThrow().segment().acceptsStart(moved)).isTrue();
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
