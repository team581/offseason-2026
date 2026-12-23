package frc.robot.auto_align;

import static frc.robot.config.CompAutoField.RIGHT_TRENCH_ALIGNTARGET;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Lines up 1.25 m out from the right trench target and drives in. Points are relative to the
 * target.
 */
final class RightTrenchAlign extends WaitingAlign {
  static final AutoSegment DIRECT =
      Trailblazer.segment("auto-align-right_trench")
          .relativeTo(RIGHT_TRENCH_ALIGNTARGET)
          .point(1.25, 0.0)
          .within(0.25)
          .point(0.0, 0.0, 0.0)
          .build();

  static final AutoSegment TO_WAIT =
      Trailblazer.segment("auto-align-right_trench-to-wait")
          .relativeTo(RIGHT_TRENCH_ALIGNTARGET)
          .point(1.25, 0.0)
          .within(0.25)
          .point(WAIT_SHORT_METERS, 0.0, 0.0)
          .build();

  static final AutoSegment FROM_WAIT =
      Trailblazer.segment("auto-align-right_trench-from-wait")
          .relativeTo(RIGHT_TRENCH_ALIGNTARGET)
          .point(0.0, 0.0, 0.0)
          .build();

  /** The mechanism is ready when align starts: drive straight in. */
  static final List<AutoSegment> READY = ImmutableList.of(DIRECT);

  /** The mechanism isn't ready: wait short of the target until it is. */
  static final List<AutoSegment> NOT_READY = ImmutableList.of(TO_WAIT, FROM_WAIT);

  RightTrenchAlign(RobotManager robot, Trailblazer trailblazer, BooleanSupplier mechanismReady) {
    super(robot, trailblazer, mechanismReady, READY, NOT_READY);
  }
}
