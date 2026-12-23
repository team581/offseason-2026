package frc.robot.auto_align;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Aligns to one target by one of two routes. If the mechanism is ready when align starts, the robot
 * drives {@code ready}. Otherwise it drives {@code notReady}, stopping at the end of each segment
 * until the mechanism is ready.
 */
public abstract class WaitingAlign extends AlignRoutine<AutoAlignState> {
  /** How far short of the target the robot waits for the mechanism: 5 inches. */
  protected static final double WAIT_SHORT_METERS = 0.127;

  private final List<AutoSegment> ready;
  private final List<AutoSegment> notReady;
  private final BooleanSupplier mechanismReady;
  private boolean isReady;

  protected WaitingAlign(
      RobotManager robot,
      Trailblazer trailblazer,
      BooleanSupplier mechanismReady,
      List<AutoSegment> ready,
      List<AutoSegment> notReady) {
    super(
        AutoAlignState.PLANNING,
        robot,
        trailblazer,
        ImmutableList.<AutoSegment>builder().addAll(ready).addAll(notReady).build());
    this.ready = ready;
    this.notReady = notReady;
    this.mechanismReady = mechanismReady;
  }

  private boolean onLastSegment() {
    return isDriving(ready.get(ready.size() - 1)) || isDriving(notReady.get(notReady.size() - 1));
  }

  /** Which segment of {@code route} is being driven, or -1. */
  private int position(List<AutoSegment> route) {
    for (int i = 0; i < route.size(); i++) {
      if (isDriving(route.get(i))) {
        return i;
      }
    }
    return -1;
  }

  @Override
  protected void afterTransition(AutoAlignState newState) {
    if (newState == AutoAlignState.PLANNING || newState == AutoAlignState.FAILED) {
      // Hold still.
      stopDriving();
    }
  }

  @Override
  protected void collectInputs() {
    isReady = mechanismReady.getAsBoolean();
  }

  @Override
  protected AutoAlignState getNextState(AutoAlignState currentState) {
    if (failure() != null) {
      return AutoAlignState.FAILED;
    }
    return switch (currentState) {
      case IDLE, ALIGNED, FAILED -> currentState;
      case PLANNING -> {
        if (position(ready) >= 0) {
          yield AutoAlignState.ALIGNING;
        }
        int waiting = position(notReady);
        if (waiting < 0) {
          yield currentState;
        }
        yield waiting == notReady.size() - 1 ? AutoAlignState.ALIGNING : AutoAlignState.WAITING;
      }
      case WAITING ->
          position(notReady) == notReady.size() - 1 ? AutoAlignState.ALIGNING : currentState;
      case ALIGNING -> atGoal() && onLastSegment() ? AutoAlignState.ALIGNED : currentState;
    };
  }

  @Override
  protected String waitingFor() {
    return switch (getState()) {
      case PLANNING -> "path plan";
      case WAITING -> {
        if (!atGoal()) {
          yield "reaching the wait point";
        }
        yield isReady ? "path plan" : "mechanism ready";
      }
      default -> "";
    };
  }

  @Override
  protected void whileInState(AutoAlignState state) {
    switch (state) {
      case PLANNING -> drive(isReady ? ready.get(0) : notReady.get(0));
      case WAITING -> {
        if (isReady && atGoal()) {
          drive(notReady.get(position(notReady) + 1));
        }
      }
      case ALIGNING -> {
        int driving = position(ready);
        if (driving >= 0 && driving < ready.size() - 1 && atGoal()) {
          drive(ready.get(driving + 1));
        }
      }
      default -> {}
    }
  }
}
