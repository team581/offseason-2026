package frc.robot.shooter_hood;

import com.ctre.phoenix6.StatusSignal;
import com.ctre.phoenix6.controls.DynamicMotionMagicVoltage;
import com.ctre.phoenix6.controls.NeutralOut;
import com.ctre.phoenix6.controls.PositionVoltage;
import com.ctre.phoenix6.controls.VoltageOut;
import com.ctre.phoenix6.hardware.TalonFX;
import com.ctre.phoenix6.sim.ChassisReference;
import com.team581.mechanisms.PowerManaged;
import com.team581.signals.Signals;
import com.team581.simkit.SimKit;
import com.team581.util.state_machines.StateMachineSubsystem;
import com.team581.util.tuning.TunablePid;
import dev.doglog.DogLog;
import edu.wpi.first.math.MathUtil;
import edu.wpi.first.math.util.Units;
import edu.wpi.first.units.measure.Angle;
import edu.wpi.first.units.measure.Current;
import edu.wpi.first.units.measure.Voltage;
import frc.robot.config.FeatureFlags;
import frc.robot.util.scheduling.SubsystemPriority;

public class ShooterHood extends StateMachineSubsystem<ShooterHoodState> implements PowerManaged {
  private static ShooterHoodGoalStatus getAngleStatus(
      double goalAngle, double currentAngle, double tolerance) {
    return MathUtil.isNear(goalAngle, currentAngle, tolerance)
        ? ShooterHoodGoalStatus.READY
        : ShooterHoodGoalStatus.WRONG_ANGLE;
  }

  static double clamp(double angleDegrees) {
    return MathUtil.clamp(angleDegrees, ShooterHoodConfig.MIN_ANGLE, ShooterHoodConfig.MAX_ANGLE);
  }

  static double distanceToFeedingAngle(double distance) {
    return FeatureFlags.REGRESSION_MODEL.getAsBoolean()
        ? ShooterHoodConfig.FEEDING_REGRESSION_MODEL.calculate(distance)
        : ShooterHoodConfig.DISTANCE_TO_FEED.get(distance);
  }

  static double distanceToScoringAngle(double distance) {
    return FeatureFlags.REGRESSION_MODEL.getAsBoolean()
        ? ShooterHoodConfig.SCORING_REGRESSION_MODEL.calculate(distance)
        : ShooterHoodConfig.DISTANCE_TO_SCORE.get(distance);
  }

  static ShooterHoodGoalStatus getGoalStatus(
      ShooterHoodState state, double goalAngle, double currentAngle) {
    return switch (state) {
      case UNHOMED -> ShooterHoodGoalStatus.UNHOMED;
      case HOMING -> ShooterHoodGoalStatus.HOMING;
      case IDLE -> ShooterHoodGoalStatus.IDLE;
      case FEEDING ->
          getAngleStatus(clamp(goalAngle), currentAngle, ShooterHoodConfig.FEEDING_TOLERANCE);
      case SCORING, ALIGN_DEMO ->
          getAngleStatus(clamp(goalAngle), currentAngle, ShooterHoodConfig.TOLERANCE);
    };
  }

  private final TalonFX motor;
  private final PositionVoltage positionVoltageRequest =
      new PositionVoltage(0).withEnableFOC(false);
  // Dynamic Motion Magic carries its own slow profile, so scoring and feeding configs are
  // untouched.
  private final DynamicMotionMagicVoltage alignDemoRequest =
      new DynamicMotionMagicVoltage(
              0,
              ShooterHoodConfig.ALIGN_DEMO_CRUISE_VELOCITY,
              ShooterHoodConfig.ALIGN_DEMO_ACCELERATION)
          .withEnableFOC(false);
  private final NeutralOut neutralRequest = new NeutralOut();

  private final VoltageOut voltageRequest = new VoltageOut(0).withEnableFOC(false);
  private double scoreDistance = 0;
  private double feedDistance = 0;
  private double currentAngle = 0;
  private double statorCurrent = 0.0;

  private double voltage = 0.0;
  private final StatusSignal<Angle> positionSignal;
  private final StatusSignal<Current> statorCurrentSignal;

  private final StatusSignal<Voltage> motorVoltageSignal;

  public ShooterHood(TalonFX motor) {
    super(SubsystemPriority.SHOOTER_HOOD, ShooterHoodState.UNHOMED);

    motor.getConfigurator().apply(ShooterHoodConfig.MOTOR_CONFIG);

    this.motor = motor;

    TunablePid.register("ShooterHood", motor, ShooterHoodConfig.MOTOR_CONFIG);

    positionSignal = motor.getPosition(false);
    statorCurrentSignal = motor.getStatorCurrent(false);
    motorVoltageSignal = motor.getMotorVoltage(false);
    Signals.forDevice(motor).addSignals(positionSignal, statorCurrentSignal, motorVoltageSignal);
  }

  /** Starts the slow auto align demo move; ignored until homed. */
  public void alignDemoRequest() {
    switch (getState()) {
      case UNHOMED, HOMING -> {
        // Do nothing, we aren't homed
      }
      default -> setStateFromRequest(ShooterHoodState.ALIGN_DEMO);
    }
  }

  @Override
  public void applyCurrentLimits(double supplyCurrentLimit) {
    motor
        .getConfigurator()
        .apply(
            ShooterHoodConfig.MOTOR_CONFIG.CurrentLimits.withSupplyCurrentLimit(
                supplyCurrentLimit));
  }

  public void feedRequest(double distance) {
    this.feedDistance = distance;
    switch (getState()) {
      case UNHOMED, HOMING -> {
        // Do nothing, we aren't homed
      }
      default -> setStateFromRequest(ShooterHoodState.FEEDING);
    }
  }

  public double getAngle() {
    return currentAngle;
  }

  public ShooterHoodGoalStatus getGoalStatus() {
    return getGoalStatus(getState(), getGoalAngle(), currentAngle);
  }

  public void homingRequest() {
    setStateFromRequest(ShooterHoodState.HOMING);
  }

  public void idleRequest() {
    switch (getState()) {
      case UNHOMED, HOMING -> {
        // Do nothing, we aren't homed
      }
      default -> setStateFromRequest(ShooterHoodState.IDLE);
    }
  }

  /** Whether the auto align demo move has arrived, using the normal at-goal check. */
  public boolean isAlignDemoReady() {
    return getState() == ShooterHoodState.ALIGN_DEMO
        && getGoalStatus() == ShooterHoodGoalStatus.READY;
  }

  public void scoreRequest(double distance) {
    this.scoreDistance = distance;
    switch (getState()) {
      case UNHOMED, HOMING -> {
        // Do nothing, we aren't homed
      }
      default -> setStateFromRequest(ShooterHoodState.SCORING);
    }
  }

  @Override
  public void simulationPeriodic() {
    var shooterHoodSimulation =
        SimKit.positionMechanism(
            "ShooterHood",
            mechanism ->
                mechanism
                    .addMotor(motor, ChassisReference.Clockwise_Positive)
                    .withMaxPosition(Units.degreesToRotations(ShooterHoodConfig.MAX_ANGLE))
                    .withMinPosition(
                        Units.degreesToRotations(ShooterHoodConfig.HOMING_END_POSITION)));

    if (getState() == ShooterHoodState.HOMING) {
      motor.setPosition(Units.degreesToRotations(ShooterHoodConfig.HOMING_END_POSITION));
      setStateFromRequest(ShooterHoodState.IDLE);
    }

    shooterHoodSimulation.update();
  }

  private double getGoalAngle() {
    return switch (getState()) {
      case UNHOMED, HOMING -> -1;
      case IDLE -> ShooterHoodConfig.IDLE_ANGLE;
      case SCORING -> distanceToScoringAngle(scoreDistance);
      case FEEDING -> distanceToFeedingAngle(feedDistance);
      case ALIGN_DEMO -> ShooterHoodConfig.ALIGN_DEMO_ANGLE;
    };
  }

  @Override
  protected void afterTransition(ShooterHoodState newState) {
    switch (newState) {
      case HOMING -> motor.setControl(voltageRequest.withOutput(ShooterHoodConfig.HOMING_VOLTAGE));

      case UNHOMED -> motor.setControl(neutralRequest);

      case ALIGN_DEMO ->
          motor.setControl(
              alignDemoRequest.withPosition(Units.degreesToRotations(clamp(getGoalAngle()))));

      default ->
          motor.setControl(
              positionVoltageRequest.withPosition(Units.degreesToRotations(clamp(getGoalAngle()))));
    }
  }

  @Override
  protected void collectInputs() {
    currentAngle = Units.rotationsToDegrees(positionSignal.getValueAsDouble());
    switch (getState()) {
      case UNHOMED, HOMING -> {
        statorCurrent = statorCurrentSignal.getValueAsDouble();
        voltage = motorVoltageSignal.getValueAsDouble();
      }
      default -> {
        statorCurrent = 0;
        voltage = 0;
      }
    }
  }

  @Override
  protected ShooterHoodState getNextState(ShooterHoodState currentState) {
    return switch (currentState) {
      case HOMING -> {
        if (statorCurrent >= ShooterHoodConfig.HOMING_CURRENT_THRESHOLD) {
          motor.setPosition(Units.degreesToRotations(ShooterHoodConfig.HOMING_END_POSITION));
          yield ShooterHoodState.IDLE;
        }
        yield currentState;
      }
      default -> currentState;
    };
  }

  @Override
  protected void whileInState(ShooterHoodState state) {
    var goalAngle = getGoalAngle();

    switch (state) {
      case SCORING, FEEDING ->
          motor.setControl(
              positionVoltageRequest.withPosition(Units.degreesToRotations(clamp(goalAngle))));
      case IDLE, ALIGN_DEMO -> {
        // Static setpoint applied on transition
      }
      case UNHOMED, HOMING -> {
        DogLog.log("ShooterHood/Motor/StatorCurrent", statorCurrent);
        DogLog.log("ShooterHood/Motor/Voltage", voltage);
      }
    }

    DogLog.log("ShooterHood/GoalStatus", getGoalStatus());
    DogLog.log("ShooterHood/Angle", currentAngle);
    DogLog.log("ShooterHood/GoalAngle", goalAngle);
  }
}
