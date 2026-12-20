package frc.robot.autos;

import static frc.robot.config.CompAutoField.fromRed;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;

/**
 * Three-cycle left-trench autonomous: sweeps neutral zone fuel across three loops through the left
 * trench and returns over the left bump to score into the Hub.
 */
public final class LeftTrenchAuto extends TrailblazerAuto<LeftTrenchAuto.State> {
  public enum Marker {
    PRIORITIZE_INTAKE,
    START_INTAKE,
    PREPARE_BUMP
  }

  public enum State {
    INTAKE_CYCLE_1,
    CROSS_BUMP_TO_SHOOT_1,
    SHOOT_1,
    INTAKE_CYCLE_2,
    CROSS_BUMP_TO_SHOOT_2,
    SHOOT_2,
    INTAKE_CYCLE_3,
    CROSS_BUMP_TO_SHOOT_3,
    SHOOT_3
  }

  private static final double RED_TRENCH_Y = FieldUtil.RED_DEPOT_TRENCH_CENTER.getY();
  private static final double RED_BUMP_Y = FieldUtil.RED_DEPOT_BUMP_CENTER.getY() + 0.13;
  private static final double RED_SHOOT_X = 13.576;
  private static final Translation2d SHOOT_POINT =
      fromRed(RED_SHOOT_X, RED_BUMP_Y, 0).getTranslation();
  private static final double SHOOT_HEADING = CompAutoField.rearToHubDegrees(SHOOT_POINT);

  private static final Pose2d BUMP_LANDING = fromRed(13.16, RED_BUMP_Y, 0);

  static final Pose2d START = fromRed(12.1, 0.469, 90);

  static final AutoSegment CYCLE_1_SEGMENT =
      Trailblazer.segment("left-trench-cycle-1")
          .maxAngularSpeed(210)
          .maxAngularAcceleration(320)
          .through(fromRed(10.089, RED_TRENCH_Y, 90))
          .within(0.15)
          .headingTolerance(15)
          .through(fromRed(8.744, 2.020, 115))
          .within(0.30)
          .headingTolerance(5)
          .through(fromRed(8.016, 3.124, 115))
          .within(0.55)
          .headingTolerance(35)
          .mark(Marker.PRIORITIZE_INTAKE)
          .through(fromRed(8.856, 3.624, 40))
          .within(0.20)
          .headingTolerance(30)
          .through(fromRed(9.356, 3.824, 0))
          .within(0.20)
          .headingTolerance(35)
          .through(fromRed(9.756, 3.524, -35))
          .within(0.30)
          .headingTolerance(15)
          .through(fromRed(10.15, RED_BUMP_Y, 0))
          .within(0.20)
          .headingTolerance(15)
          .through(fromRed(10.6, RED_BUMP_Y, 0))
          .within(0.30)
          .headingTolerance(5)
          .mark(Marker.PREPARE_BUMP)
          .through(BUMP_LANDING)
          .within(0.25)
          .face(180)
          .reachHeadingBefore(0.25)
          .headingTolerance(12)
          .stopAt(SHOOT_POINT)
          .face(SHOOT_HEADING)
          .build();

  static final AutoSegment CYCLE_2_SEGMENT =
      Trailblazer.segment("left-trench-cycle-2")
          .maxAngularSpeed(210)
          .maxAngularAcceleration(320)
          .through(fromRed(13.2, RED_TRENCH_Y, -175))
          .within(0.35)
          .headingTolerance(15)
          .through(fromRed(12.5, RED_TRENCH_Y, -179))
          .within(0.20)
          .headingTolerance(5)
          .mark(Marker.START_INTAKE)
          .through(fromRed(10.9, RED_TRENCH_Y, -179))
          .within(0.30)
          .headingTolerance(15)
          .through(fromRed(10.228, 1.269, 140))
          .within(0.40)
          .headingTolerance(10)
          .through(fromRed(9.040, 2.516, 135))
          .within(0.40)
          .headingTolerance(10)
          .through(fromRed(8.300, 3.259, 100))
          .within(0.50)
          .headingTolerance(25)
          .through(fromRed(9.156, 3.814, 10))
          .within(0.40)
          .headingTolerance(15)
          .through(fromRed(10.556, 4.024, 0))
          .within(0.20)
          .headingTolerance(15)
          .through(fromRed(9.556, 2.924, -15))
          .within(0.20)
          .headingTolerance(25)
          .through(fromRed(10.5, RED_BUMP_Y, 0))
          .within(0.20)
          .headingTolerance(25)
          .mark(Marker.PREPARE_BUMP)
          .through(BUMP_LANDING)
          .within(0.25)
          .face(180)
          .reachHeadingBefore(0.25)
          .headingTolerance(12)
          .stopAt(SHOOT_POINT)
          .face(SHOOT_HEADING)
          .build();

  static final AutoSegment CYCLE_3_SEGMENT =
      Trailblazer.segment("left-trench-cycle-3")
          .maxAngularSpeed(210)
          .maxAngularAcceleration(320)
          .through(fromRed(13.2, RED_TRENCH_Y, -175))
          .within(0.35)
          .headingTolerance(15)
          .through(fromRed(12.5, RED_TRENCH_Y, -179))
          .within(0.20)
          .headingTolerance(5)
          .mark(Marker.START_INTAKE)
          .through(fromRed(10.9, RED_TRENCH_Y, -179))
          .within(0.20)
          .headingTolerance(15)
          .through(fromRed(9.6, 1.716, 130))
          .within(0.40)
          .headingTolerance(25)
          .through(fromRed(8.7, 2.476, 90))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(8.600, 3.759, 70))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(9.31, 3.769, -32))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(9.7, RED_BUMP_Y, 0))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(10.6, RED_BUMP_Y, 0))
          .within(0.30)
          .headingTolerance(25)
          .mark(Marker.PREPARE_BUMP)
          .through(BUMP_LANDING)
          .within(0.25)
          .face(180)
          .reachHeadingBefore(0.25)
          .headingTolerance(12)
          .stopAt(SHOOT_POINT)
          .face(SHOOT_HEADING)
          .build();

  private final AutoSegment scoreSegment;

  public LeftTrenchAuto(RobotManager robot, Trailblazer trailblazer) {
    super(
        State.INTAKE_CYCLE_1,
        START,
        robot,
        trailblazer,
        CYCLE_1_SEGMENT,
        CYCLE_2_SEGMENT,
        CYCLE_3_SEGMENT);
    scoreSegment = AutoActions.scoreSegment(CYCLE_1_SEGMENT);
  }

  @Override
  protected void afterTransition(State newState) {
    switch (newState) {
      case INTAKE_CYCLE_1 -> {
        drive(CYCLE_1_SEGMENT);
        AutoActions.startFirstIntakeCycle(robot);
      }
      case INTAKE_CYCLE_2 -> {
        drive(CYCLE_2_SEGMENT);
        AutoActions.startNextCycle(robot);
      }
      case INTAKE_CYCLE_3 -> {
        drive(CYCLE_3_SEGMENT);
        AutoActions.startNextCycle(robot);
      }
      case CROSS_BUMP_TO_SHOOT_1 -> {
        robot.powerManager.idleRequest();
        robot.cancelIntakeRequest();
        AutoActions.requestBumpCrossing(this, BUMP_LANDING);
      }
      case CROSS_BUMP_TO_SHOOT_2 -> AutoActions.requestBumpCrossing(this, BUMP_LANDING);
      case CROSS_BUMP_TO_SHOOT_3 -> {
        robot.idleRequest();
        AutoActions.requestBumpCrossing(this, BUMP_LANDING);
      }
      case SHOOT_1 -> stopDriving();
      case SHOOT_2, SHOOT_3 -> {
        robot.cancelIntakeRequest();
        stopDriving();
      }
    }
  }

  @Override
  protected State getNextState(State currentState) {
    return switch (currentState) {
      case INTAKE_CYCLE_1 ->
          passedMarker(Marker.PREPARE_BUMP) ? State.CROSS_BUMP_TO_SHOOT_1 : currentState;
      case CROSS_BUMP_TO_SHOOT_1 ->
          AutoActions.finishedBumpCrossing(robot) ? State.SHOOT_1 : currentState;
      case SHOOT_1 -> AutoActions.finishedShooting(this) ? State.INTAKE_CYCLE_2 : currentState;
      case INTAKE_CYCLE_2 ->
          passedMarker(Marker.PREPARE_BUMP) ? State.CROSS_BUMP_TO_SHOOT_2 : currentState;
      case CROSS_BUMP_TO_SHOOT_2 ->
          AutoActions.finishedBumpCrossing(robot) ? State.SHOOT_2 : currentState;
      case SHOOT_2 -> AutoActions.finishedShooting(this) ? State.INTAKE_CYCLE_3 : currentState;
      case INTAKE_CYCLE_3 ->
          passedMarker(Marker.PREPARE_BUMP) ? State.CROSS_BUMP_TO_SHOOT_3 : currentState;
      case CROSS_BUMP_TO_SHOOT_3 ->
          AutoActions.finishedBumpCrossing(robot) ? State.SHOOT_3 : currentState;
      case SHOOT_3 -> currentState;
    };
  }

  @Override
  protected void whileInState(State state) {
    switch (state) {
      case INTAKE_CYCLE_1 -> {
        if (passedMarker(Marker.PRIORITIZE_INTAKE)) {
          robot.powerManager.prioritizeIntakeRequest();
        }
      }
      case INTAKE_CYCLE_2, INTAKE_CYCLE_3 -> {
        if (passedMarker(Marker.START_INTAKE)) {
          robot.intakeAutoRequest();
        }
      }
      case CROSS_BUMP_TO_SHOOT_1, CROSS_BUMP_TO_SHOOT_2, CROSS_BUMP_TO_SHOOT_3 ->
          AutoActions.whileCrossingBump(this, BUMP_LANDING);
      case SHOOT_1 -> {
        AutoActions.scoreInPlace(this, scoreSegment);
        prepareNext(CYCLE_2_SEGMENT);
      }
      case SHOOT_2 -> {
        AutoActions.scoreInPlace(this, scoreSegment);
        prepareNext(CYCLE_3_SEGMENT);
      }
      case SHOOT_3 -> AutoActions.scoreInPlace(this, scoreSegment);
    }
  }
}
