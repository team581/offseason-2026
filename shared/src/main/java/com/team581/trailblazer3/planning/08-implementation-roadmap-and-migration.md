# Integration status

## Implemented

- Static auto segments, rounded geometry, heading plans, speed profiling, and command limiting.
- Teleop auto align to the front of the Hub and the right trench.
- Wheel force feedforwards, and predicted wheel response in logs and the preview.
- Comp auto state machines, previews, and regression tests.
- Shared carpet defaults and field keepouts for robot and preview.
- Batch working-tree versus branch comparisons.

## When moving to another robot

- Supply its physical drivetrain data and measured carpet calibration.
- Supply the field geometry, bumper dimensions, and keepouts.
- Use one clock domain and field-relative measured speeds.
- Send commands through the dedicated trajectory drive request.
- Verify both alliances, stops, corners, heading gates, displaced starts, and bump recovery.
- Measure control-loop timing on the target controller.

## Outside the current implementation

- Auto align to the right climb tower.
- Dynamic target policies and shared-axis teleop assists.
- Driving from the predicted wheel response. Check it against logs from a real robot first.
- Trailblazer turning the robot while it aims: swerve still does. Trailblazer only leaves room for the turn.
- Live supply-limit inputs.
- Hardware qualification for a future robot.
