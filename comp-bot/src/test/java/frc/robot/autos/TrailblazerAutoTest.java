package frc.robot.autos;

import static org.assertj.core.api.Assertions.assertThat;
import static org.junit.jupiter.api.Assertions.assertEquals;
import static org.junit.jupiter.api.Assertions.assertNotEquals;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.TickResult;
import com.team581.trailblazer3.TickResult.RuntimeStatus;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FieldUtil;
import edu.wpi.first.hal.HAL;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Rotation2d;
import edu.wpi.first.math.kinematics.ChassisSpeeds;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import frc.robot.deploy.DeployState;
import frc.robot.shooter_hood.ShooterHoodState;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.atomic.AtomicInteger;
import org.junit.jupiter.api.Test;

final class TrailblazerAutoTest {
  private enum SequenceState {
    DRIVE_LEG,
    WAIT_READY,
    SHORT_PAUSE,
    DONE
  }

  private enum SingleDriveState {
    DRIVE,
    DONE
  }

  private enum TestMarker {
    MIDPOINT
  }

  private static TickResult stepKinematics(
      Trailblazer planner, double[] time, Pose2d[] pose, ChassisSpeeds[] speeds) {
    var result = planner.update(pose[0], speeds[0]);
    var cmd = result.commandedFieldSpeeds();
    double dt = 0.02;
    pose[0] =
        new Pose2d(
            pose[0].getX() + cmd.vxMetersPerSecond * dt,
            pose[0].getY() + cmd.vyMetersPerSecond * dt,
            pose[0].getRotation().plus(Rotation2d.fromRadians(cmd.omegaRadiansPerSecond * dt)));
    speeds[0] = cmd;
    time[0] += dt;
    return result;
  }

  @Test
  void aRobotPushedOffItsShotPlansItsWayBackWithoutPausingTheAuto() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var work = new ArrayDeque<Runnable>();
    double[] time = {10};
    var planner = TestRobot.trailblazer(() -> time[0], work::add);
    var shot = new Pose2d(2, 2, Rotation2d.kZero);
    var score = Trailblazer.segment("score").point(shot).build();
    var steps = new AtomicInteger();
    var auto =
        new TrailblazerAuto<>(SingleDriveState.DRIVE, shot, TestRobot.robotManager(), planner) {
          @Override
          protected void whileInState(SingleDriveState state) {
            steps.incrementAndGet();
            AutoActions.scoreInPlace(this, score);
          }
        };

    // Inside the tolerance nothing is planned.
    auto.robot.localization.resetPose(CompAutoField.offset(shot, 0.2, 0));
    auto.periodic();
    assertThat(work).isEmpty();

    Pose2d[] pose = {CompAutoField.offset(shot, 0.6, 0)};
    ChassisSpeeds[] speeds = {new ChassisSpeeds()};
    auto.robot.localization.resetPose(pose[0]);
    for (int i = 0; i < 5; i++) {
      auto.periodic();
      // It starts back right away, before its path is planned.
      assertThat(stepKinematics(planner, time, pose, speeds).status())
          .isEqualTo(RuntimeStatus.RUNNING);
    }
    assertThat(pose[0].getX()).isLessThan(CompAutoField.offset(shot, 0.6, 0).getX());
    assertThat(steps).hasValue(6);
    assertThat(work).hasSize(1);
    work.removeFirst().run();

    // It gets back inside the tolerance.
    auto.periodic();
    assertThat(stepKinematics(planner, time, pose, speeds).status())
        .isEqualTo(RuntimeStatus.RUNNING);
    for (int i = 0; i < 100; i++) {
      auto.robot.localization.resetPose(pose[0]);
      auto.periodic();
      stepKinematics(planner, time, pose, speeds);
    }
    assertThat(pose[0].getTranslation().getDistance(shot.getTranslation())).isLessThan(0.3);
    assertThat(work).isEmpty();
  }

  @Test
  void aSegmentLeftOutOfTheConstructorStopsTheAuto() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var work = new ArrayDeque<Runnable>();
    var planner = TestRobot.trailblazer(() -> 0, work::add);
    var start = new Pose2d(2, 2, Rotation2d.kZero);
    var declared = Trailblazer.segment("declared").point(3, 2, 0).build();
    var forgotten = Trailblazer.segment("forgotten").point(4, 2, 0).build();
    var auto =
        new TrailblazerAuto<>(
            SingleDriveState.DRIVE, start, TestRobot.robotManager(), planner, declared) {
          @Override
          protected void afterTransition(SingleDriveState state) {
            drive(forgotten);
          }
        };

    auto.robot.localization.resetPose(start);
    auto.periodic();
    assertThat(work).isEmpty();
    assertThat(auto.canDrive()).isFalse();
    assertThat(planner.update(start, new ChassisSpeeds()).status()).isEqualTo(RuntimeStatus.IDLE);
  }

  @Test
  void autoPreparedWhileDisabledCommandsTowardAllianceWall() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    double[] time = {0};
    var planner = TestRobot.trailblazer(() -> time[0]);
    for (var alliance : Alliance.values()) {
      TestRobot.alliance(alliance);
      var rightAuto = new TrailblazerTrenchAuto(TestRobot.robotManager(), planner);
      var rightStart = rightAuto.startPose();
      var deploy = rightAuto.robot.hopperManager.deploy;
      var hood = TestRobot.shooterHood();
      deploy.cancelOutwardHomingRequest();
      int hoodHomingRequests = TestRobot.hoodHomingRequests();
      assertThat(rightAuto.isNearStartPose(rightStart)).isTrue();
      assertThat(rightAuto.isNearStartPose(Pose2d.kZero)).isFalse();

      // Planning in teleop-disabled doesn't start the auto's mechanism requests.
      rightAuto.prepareWhileDisabled(rightStart, false, false);
      assertThat(deploy.getState()).isNotEqualTo(DeployState.HOME_OUTWARD);
      assertThat(TestRobot.hoodHomingRequests()).isEqualTo(hoodHomingRequests);

      rightAuto.prepareWhileDisabled(rightStart, true, true);
      assertThat(TestRobot.hoodHomingRequests()).isEqualTo(hoodHomingRequests + 1);
      assertThat(deploy.getState()).isEqualTo(DeployState.HOME_OUTWARD);
      assertThat(hood.getState()).isEqualTo(ShooterHoodState.HOMING);
      assertThat(planner.lastResult().commandedFieldSpeeds()).isEqualTo(new ChassisSpeeds());

      time[0] += 30;
      rightAuto.prepareWhileDisabled(rightStart, true, true);
      rightAuto.robot.localization.resetPose(rightStart);
      rightAuto.periodic();
      assertThat(TestRobot.hoodHomingRequests()).isEqualTo(hoodHomingRequests + 1);
      var rightResult = planner.update(rightStart, new ChassisSpeeds());
      assertEquals(RuntimeStatus.RUNNING, rightResult.status());
      assertThat(
              rightResult.commandedFieldSpeeds().vxMetersPerSecond
                  * rightStart.getRotation().getCos())
          .isPositive();
      time[0] += 0.02;
      planner.stop();
      time[0] += 0.02;

      var leftAuto =
          new TrailblazerAuto<>(
              SingleDriveState.DRIVE,
              CompAutoField.LEFT_TRENCH_START,
              TestRobot.robotManager(),
              planner,
              LeftTrenchLeaveAuto.LEAVE_TRENCH_SEGMENT) {
            @Override
            protected void afterTransition(SingleDriveState newState) {
              if (newState == SingleDriveState.DRIVE) {
                drive(LeftTrenchLeaveAuto.LEAVE_TRENCH_SEGMENT);
              } else {
                stopDriving();
              }
            }

            @Override
            protected SingleDriveState getNextState(SingleDriveState currentState) {
              return currentState == SingleDriveState.DRIVE && atGoal()
                  ? SingleDriveState.DONE
                  : currentState;
            }
          };
      var leftStart = leftAuto.startPose();
      assertThat(leftAuto.isNearStartPose(leftStart)).isTrue();
      leftAuto.prepareWhileDisabled(leftStart, true, true);

      leftAuto.robot.localization.resetPose(leftStart);
      leftAuto.periodic();
      var leftResult = planner.update(leftStart, new ChassisSpeeds());
      assertEquals(RuntimeStatus.RUNNING, leftResult.status());
      assertThat(
              leftResult.commandedFieldSpeeds().vxMetersPerSecond
                  * leftStart.getRotation().getCos())
          .isPositive();
      time[0] += 0.02;
      planner.stop();
      time[0] += 0.02;
    }
    TestRobot.alliance(Alliance.Blue);
  }

  @Test
  void doNothingProvidesTheAllianceStartingPoseForDisabledReset() {
    var planner = TestRobot.trailblazer(() -> 0);
    TestRobot.alliance(Alliance.Blue);
    var blueAuto = new DoNothingAuto(TestRobot.robotManager(), planner);
    TestRobot.alliance(Alliance.Red);
    var redAuto = new DoNothingAuto(TestRobot.robotManager(), planner);
    TestRobot.alliance(Alliance.Blue);

    assertThat(blueAuto.startPose()).isEqualTo(Pose2d.kZero);
    assertThat(redAuto.startPose()).isEqualTo(FieldUtil.pathflip(Pose2d.kZero));
  }

  @Test
  void failedLivePlanStopsTheAutoWithoutSubmittingMoreWork() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var work = new ArrayDeque<Runnable>();
    var planner = TestRobot.trailblazer(() -> 0, work::add);
    var robot = TestRobot.robotManager();
    var start = new Pose2d(2, 2, Rotation2d.kZero);
    var reversal = Trailblazer.segment("reversal").point(3, 2).within(0).point(start).build();
    var auto =
        new TrailblazerAuto<>(SingleDriveState.DRIVE, start, robot, planner, reversal) {
          @Override
          protected void afterTransition(SingleDriveState state) {
            drive(reversal);
          }
        };

    robot.localization.resetPose(start);
    auto.periodic();
    work.removeFirst().run();
    auto.periodic();
    auto.periodic();

    assertThat(auto.canDrive()).isFalse();
    assertThat(work).isEmpty();
    assertThat(planner.update(start, new ChassisSpeeds()).status()).isEqualTo(RuntimeStatus.IDLE);
  }

  @Test
  void mixedRedAndBlueAuthoringKeepsTheSelectedAllianceCoordinates() {
    var blue = CompAutoField.pose(2.0, 3.0, 45);
    var red = CompAutoField.fromRed(12.0, 6.0, -90);
    var segment = Trailblazer.segment("mixed-frames").point(blue).point(red).build();

    assertEquals(
        blue, segment.forAlliance(Alliance.Blue, CompAutoField.FIELD).goals().get(0).pose());
    var redGoal = segment.forAlliance(Alliance.Red, CompAutoField.FIELD).goals().get(1).pose();
    assertEquals(12.0, redGoal.getX(), 1e-12);
    assertEquals(6.0, redGoal.getY(), 1e-12);
    assertEquals(-90, redGoal.getRotation().getDegrees(), 1e-12);
  }

  @Test
  void shiftedStartIsPlannedAgainFromWhereTheRobotIs() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var work = new ArrayDeque<Runnable>();
    var planner = TestRobot.trailblazer(() -> 0, work::add);
    var robot = TestRobot.robotManager();
    var auto = new TrailblazerTrenchAuto(robot, planner);
    var segment = TrailblazerTrenchAuto.LEAVE_TRENCH_SEGMENT;
    var nominal = auto.startPose();
    auto.prepareWhileDisabled(nominal, true, true);
    work.removeFirst().run();
    auto.prepareWhileDisabled(nominal, true, true);
    assertThat(planner.isReady(segment, Alliance.Blue, nominal)).isTrue();

    // The robot was moved after planning: it leaves from where it is while that is planned, and the
    // auto's steps wait for it.
    var shifted = CompAutoField.offset(nominal, 0.12, 0);
    robot.localization.resetPose(shifted);
    auto.periodic();
    auto.periodic();
    assertThat(work).hasSize(1);
    assertThat(auto.canDrive()).isFalse();
    assertThat(planner.update(shifted, new ChassisSpeeds()).status())
        .isEqualTo(RuntimeStatus.RUNNING);

    work.removeFirst().run();
    var measured = CompAutoField.offset(shifted, 0.01, 0);
    robot.localization.resetPose(measured);
    auto.periodic();
    assertThat(work).isEmpty();
    assertThat(auto.canDrive()).isTrue();
    assertThat(planner.isReady(segment, Alliance.Blue, shifted)).isTrue();
    assertThat(planner.isReady(segment, Alliance.Blue, nominal)).isFalse();
    assertThat(planner.update(measured, new ChassisSpeeds()).status())
        .isEqualTo(RuntimeStatus.RUNNING);
  }

  @Test
  void startsFirstSegmentWhileLaterSegmentsAreStillQueued() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    var work = new ArrayDeque<Runnable>();
    var planner = TestRobot.trailblazer(() -> 0, work::add);
    var robot = TestRobot.robotManager();
    var auto = new RightTrenchAuto(robot, planner);
    var start = auto.startPose();

    auto.prepareWhileDisabled(start, true, true);
    work.removeFirst().run();
    assertThat(work).isNotEmpty();
    assertThat(auto.isPlanning()).isTrue();
    auto.prepareWhileDisabled(start, true, true);

    robot.localization.resetPose(start);
    auto.periodic();
    var enabled = planner.update(start, new ChassisSpeeds());
    assertThat(enabled.status()).isEqualTo(RuntimeStatus.RUNNING);
    assertThat(enabled.commandedFieldSpeeds()).isNotEqualTo(new ChassisSpeeds());
  }

  @Test
  void stateMachineAutoRunsTransitionsMarkersAndTimeoutsInOrder() {
    assertThat(HAL.initialize(500, 0)).isTrue();
    TestRobot.alliance(Alliance.Blue);
    double[] time = {10.0};
    var planner = TestRobot.trailblazer(() -> time[0]);
    Pose2d[] pose = {CompAutoField.pose(1.5, 2.5, 0.0)};
    ChassisSpeeds[] speeds = {new ChassisSpeeds()};
    List<String> log = new ArrayList<>();
    boolean[] ready = {false};
    AtomicInteger waitLoops = new AtomicInteger(0);

    AutoSegment leg1 =
        Trailblazer.segment("leg1")
            .maxSpeed(3.0)
            .point(2.5, 2.5)
            .within(0.20)
            .mark(TestMarker.MIDPOINT)
            .point(3.0, 2.5, 0.0)
            .build();

    var auto =
        new TrailblazerAuto<SequenceState>(
            SequenceState.DRIVE_LEG, pose[0], TestRobot.robotManager(), planner, leg1) {
          boolean loggedMidpoint = false;

          @Override
          protected void afterTransition(SequenceState newState) {
            switch (newState) {
              case DRIVE_LEG -> {
                log.add("drive_start");
                drive(leg1);
              }
              case WAIT_READY -> {
                log.add("wait_start");
                stopDriving();
                ready[0] = true;
              }
              case SHORT_PAUSE -> stopDriving();
              case DONE -> log.add("done");
            }
          }

          @Override
          protected SequenceState getNextState(SequenceState currentState) {
            return switch (currentState) {
              case DRIVE_LEG -> atGoal() ? SequenceState.WAIT_READY : currentState;
              case WAIT_READY -> ready[0] ? SequenceState.SHORT_PAUSE : currentState;
              case SHORT_PAUSE -> timeout(0.04) ? SequenceState.DONE : currentState;
              case DONE -> currentState;
            };
          }

          @Override
          protected void whileInState(SequenceState state) {
            if (state == SequenceState.DRIVE_LEG
                && !loggedMidpoint
                && passedMarker(TestMarker.MIDPOINT)) {
              loggedMidpoint = true;
              log.add("midpoint");
            } else if (state == SequenceState.WAIT_READY) {
              waitLoops.incrementAndGet();
            }
          }
        };

    auto.robot.localization.resetPose(pose[0]);
    auto.prepareWhileDisabled(pose[0], true, false);
    auto.periodic();
    assertEquals(ImmutableList.of("drive_start"), log);
    assertEquals(SequenceState.DRIVE_LEG, auto.getState());
    stepKinematics(planner, time, pose, speeds);
    assertNotEquals("KEEPOUT_VIOLATION", planner.lastResult().diagnostic());

    int steps = 0;
    while (auto.getState() != SequenceState.WAIT_READY && steps++ < 250) {
      auto.periodic();
      if (auto.getState() != SequenceState.WAIT_READY) {
        stepKinematics(planner, time, pose, speeds);
        assertNotEquals("KEEPOUT_VIOLATION", planner.lastResult().diagnostic());
      }
    }

    assertEquals(SequenceState.WAIT_READY, auto.getState());
    assertEquals(1, waitLoops.get());
    assertThat(log).contains("midpoint");
    stepKinematics(planner, time, pose, speeds);

    auto.periodic();
    assertEquals(SequenceState.SHORT_PAUSE, auto.getState());
    stepKinematics(planner, time, pose, speeds);

    for (int i = 0; i < 6 && auto.getState() != SequenceState.DONE; i++) {
      auto.periodic();
      stepKinematics(planner, time, pose, speeds);
    }
    assertEquals(SequenceState.DONE, auto.getState());
    assertEquals(ImmutableList.of("drive_start", "midpoint", "wait_start", "done"), log);
    assertThat(auto.isNearStartPose(CompAutoField.pose(1.6, 2.5, 5.0))).isTrue();
    assertThat(auto.isNearStartPose(Pose2d.kZero)).isFalse();
  }
}
