package frc.robot.auto_align;

import static frc.robot.config.CompAutoField.HUB_FRONT_SHOT;

import com.google.common.collect.ImmutableList;
import com.team581.trailblazer3.AutoSegment;
import com.team581.trailblazer3.Trailblazer;
import frc.robot.robot_manager.RobotManager;
import java.util.List;
import java.util.function.BooleanSupplier;

/**
 * Lines up a meter in front of the hub front shot and drives in, backward. Points are relative to
 * the shot.
 */
final class HubFrontAlign extends WaitingAlign {
  static final AutoSegment DIRECT =
      Trailblazer.segment("auto-align-hub_front")
          .relativeTo(HUB_FRONT_SHOT)
          .point(-1.0, 0.0)
          .within(0.25)
          .point(0.0, 0.0, 180.0)
          .build();

  static final AutoSegment TO_WAIT =
      Trailblazer.segment("auto-align-hub_front-to-wait")
          .relativeTo(HUB_FRONT_SHOT)
          .point(-1.0, 0.0)
          .within(0.25)
          .point(-WAIT_SHORT_METERS, 0.0, 180.0)
          .build();

  static final AutoSegment FROM_WAIT =
      Trailblazer.segment("auto-align-hub_front-from-wait")
          .relativeTo(HUB_FRONT_SHOT)
          .point(0.0, 0.0, 180.0)
          .build();

  /** The mechanism is ready when align starts: drive straight in. */
  static final List<AutoSegment> READY = ImmutableList.of(DIRECT);

  /** The mechanism isn't ready: wait short of the shot until it is. */
  static final List<AutoSegment> NOT_READY = ImmutableList.of(TO_WAIT, FROM_WAIT);

  HubFrontAlign(RobotManager robot, Trailblazer trailblazer, BooleanSupplier mechanismReady) {
    super(robot, trailblazer, mechanismReady, READY, NOT_READY);
  }
}
