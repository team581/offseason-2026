# Heading and rotation

- Implementation: `math/HeadingSchedule`, `HeadingPlanner`, `RotationBudgetEstimator`.
- Heading is independent of travel direction.
- A pose waypoint supplies a fixed heading. A translation waypoint supplies position only.
- Other targets can face travel or a field point with a mechanism offset.

## Scheduling

- Fixed headings use a continuous spatial schedule over path progress.
- The schedule is sampled at `max(progress, highWater)`: pushed back, the robot holds the heading it reached instead of unwinding.
- Facing travel, facing a point, and turning in place use the time-based reference in `HeadingPlanner.step`. It cruises below the command cap so a robot that falls behind can catch up, and brakes from the measured heading and yaw rate with a lead of 1.5 drive lags plus half a loop.
- Heading offsets move the anchor before or after the waypoint in meters.
- `clockwise` and `counterClockwise` choose the turn direction; the default is shortest.
- The turn is spread over the path as written, whatever is beside it. If a corner of the bumpers sweeps into an obstacle, the clip check reports a TURN clip and the author changes the path, for example with `reachHeadingBefore`.
- Time-based heading demand reserves module speed and traction in the translation profile (`RotationBudgetEstimator`); a heading over progress is a per-module limit in the profile itself.
- A segment that starts from rest waits for the wheels: given measured module angles, the references hold for `max |Δφ| / steerRate` (modulo 180°) while the command points the wheels along the path at 0.05 m/s.

## Gates and completion

- Soft headings allow translation to continue.
- Hard gates hold progress at the heading anchor until readiness or the existing bypass condition.
- Stop goals check heading error, angular speed, position, linear speed, and dwell.
- Heading passage diagnostics record error at the anchor.

## Feedback

- Spatial tracking uses heading P and angular-rate D, with lag compensation in feedforward.
- Other heading tracking uses a lag-derived P capped by the robot's calibrated `headingP`.
- Existing gains live in `config/TrailblazerConfig`.
- Verify both alliances, directed turns, clips, and missed-loop recovery after changes.
