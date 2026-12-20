package frc.robot.autos;

import static frc.robot.config.CompAutoField.fromRed;

import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import com.team581.util.FieldUtil;
import edu.wpi.first.math.geometry.Pose2d;
import edu.wpi.first.math.geometry.Translation2d;
import edu.wpi.first.wpilibj.DriverStation.Alliance;
import frc.robot.config.CompAutoField;
import frc.robot.robot_manager.RobotManager;
import frc.robot.shooter.ShooterConfig;

public final class RightTrenchAuto extends TrailblazerAuto<RightTrenchAuto.State> {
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

  private static final double RED_TRENCH_Y = FieldUtil.RED_OUTPOST_TRENCH_CENTER.getY();
  private static final double RED_BUMP_Y = FieldUtil.RED_OUTPOST_BUMP_CENTER.getY() - 0.13;
  private static final double RED_SHOOT_X = 13.576;
  private static final Translation2d SHOOT_POINT =
      fromRed(RED_SHOOT_X, RED_BUMP_Y, 0).getTranslation();
  private static final double SHOOT_HEADING = CompAutoField.rearToHubDegrees(SHOOT_POINT);

  private static final Pose2d BUMP_LANDING = fromRed(13.16, RED_BUMP_Y, 0);

  static final Pose2d START = fromRed(12.1, 7.6, -90);

  static final AutoSegment CYCLE_1_SEGMENT =
      Trailblazer.segment("cycle-1")
          .through(fromRed(10.089, RED_TRENCH_Y, -90))
          .within(0.25)
          .headingTolerance(15)
          .through(fromRed(8.844, 6.049, -100))
          .within(0.30)
          .headingTolerance(10)
          .through(fromRed(8.816, 4.945, -60))
          .within(0.55)
          .headingTolerance(14)
          .mark(Marker.PRIORITIZE_INTAKE)
          .through(fromRed(9.156, 4.445, -20))
          .within(0.25)
          .headingTolerance(30)
          .through(fromRed(9.756, 4.445, 15))
          .within(0.30)
          .headingTolerance(25)
          // .through(fromRed(9.856, 4.545, 35)).within(0.30).headingTolerance(15)
          .through(fromRed(10.4, RED_BUMP_Y, 0))
          .within(0.25)
          .headingTolerance(15)
          .mark(Marker.PREPARE_BUMP)
          .through(BUMP_LANDING)
          .within(0.25)
          .face(180)
          .reachHeadingBefore(0.25)
          .headingTolerance(12)
          .stopAt(SHOOT_POINT)
          .face(SHOOT_HEADING)
          .build();

  // The three 179° anchors give the heading controller a hold through the trench.
  static final AutoSegment CYCLE_2_SEGMENT =
      Trailblazer.segment("cycle-2")
          .through(fromRed(13.2, RED_TRENCH_Y, 179))
          .within(0.35)
          .headingTolerance(6)
          .through(fromRed(12.5, RED_TRENCH_Y, 179))
          .within(0.20)
          .headingTolerance(5)
          .mark(Marker.START_INTAKE)
          .through(fromRed(10.9, RED_TRENCH_Y, -175))
          .within(0.30)
          .headingTolerance(5)
          .through(fromRed(10.228, 6.8, -130))
          .within(0.40)
          .headingTolerance(10)
          .through(fromRed(9.240, 5.553, -115))
          .within(0.40)
          .headingTolerance(15)
          .through(fromRed(8.900, 4.81, -75))
          .within(0.50)
          .headingTolerance(25)
          .through(fromRed(9.356, 4.255, -10))
          .within(0.40)
          .headingTolerance(25)
          .through(fromRed(10.556, 4.045, 0))
          .within(0.20)
          .headingTolerance(15)
          .through(fromRed(9.956, 5.145, 0))
          .within(0.30)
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
      Trailblazer.segment("cycle-3")
          .through(fromRed(13.2, RED_TRENCH_Y, 179))
          .within(0.35)
          .headingTolerance(6)
          .through(fromRed(12.5, RED_TRENCH_Y, 179))
          .within(0.20)
          .headingTolerance(5)
          .mark(Marker.START_INTAKE)
          .through(fromRed(10.9, RED_TRENCH_Y, 179))
          .within(0.20)
          .headingTolerance(5)
          .through(fromRed(9.6, 6.353, -135))
          .within(0.40)
          .headingTolerance(15)
          .through(fromRed(8.8, 5.593, -90))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(8.800, 4.31, -70))
          .within(0.30)
          .headingTolerance(25)
          .through(fromRed(9.31, 4.3, 32))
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

  /** Returns the stop pose with the rear shooter aimed at the hub on the selected alliance. */
  static Pose2d shootPose(Alliance alliance) {
    return CompAutoField.pose(
        new Pose2d(
            SHOOT_POINT,
            ShooterConfig.calculateAimingAngle(SHOOT_POINT, FieldUtil.BLUE_HUB_TRANSLATION)),
        alliance);
  }

  private final AutoSegment scoreSegment;

  /** Creates the three-cycle right-trench state machine for the given robot context. */
  public RightTrenchAuto(RobotManager robot, Trailblazer trailblazer) {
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
