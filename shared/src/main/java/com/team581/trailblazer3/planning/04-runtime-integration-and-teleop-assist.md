# Runtime integration

- Implementation: `Trailblazer`. Robot wrappers: `frc.robot.autos.TrailblazerAuto` (autos), `frc.robot.auto_align.AlignRoutine` (auto align), and `frc.robot.autos.TrajectoryDriver` (sends speeds to swerve for both).
- Give it the robot's `TrailblazerConfig`, the field clearance, and a seconds clock. The field is used only to report clips and keepout entries; planning and following never read it.
- Measurements and output speeds are field-relative.
- For the whole flow, see [the diagram](README.md).

## Calls

| Call | Effect |
|---|---|
| `plan(segment, alliance, pose, speeds)` | Plan on the background thread, from where the robot will be when it's done |
| `planInOrder(segments, alliance, start)` | Plan an auto's segments, each from where the last one ends |
| `prepare(...)` | Plan if needed; says `READY`, `PLANNING`, or `FAILED` |
| `drive(segment, alliance)` | Start a finished plan, going on from the last command |
| `update(pose, speeds, headingOverride)` | Work out this loop's command |
| `passedMarker(marker)`, `atGoal()` | How far the robot got |
| `stop()` | Stop following; `update` commands zero |
| `forget(segments)` | Throw plans away, including failed ones |

## Finishing

- A stop finishes after the robot is at the point, facing its heading, and settled.
- A moving finish (`endSpeed`) finishes when the robot crosses the point. The next `drive` ramps on from the last command. If there isn't one, the robot brakes along the extra line.
- `Trailblazer3/Timing/*` logs both `FINISH_REACHED` (crossed) and `COMPLETED`.

## Failure and recovery

- A plan that fails stays failed until `forget`, with the reason in `planFailure`. It isn't retried every loop.
- An auto whose plan fails idles for the rest of autonomous. An align goes to `FAILED` and holds still until the button is pressed again.
- `driveLive` failing doesn't stop the auto: its state machine goes on, so give that state a `timeout`.
- Duplicate timestamps return the cached result.
- A pose or speed that isn't finite commands zero until it is.
- Backward time or a gap over 250 ms logs `MISSED_TICK_RECOVERY` and starts again from the measured motion.
- Off-track error recovers smoothly onto the fixed path using cross-track control, and starts again from the measured speed after a long collision.
- Being pushed or a vision jump never changes the path to avoid an obstacle. A pose inside a keepout while driving sets `inKeepout()` and logs `Trailblazer3/KeepoutViolation`.

## Clips

- Every planned path is checked once when it is built. `Trailblazer.clips(segments, alliance)` lists the clips of an auto's segments, with the obstacle named and the contact point in the Blue frame.
- `Autos.updateFaults` raises a warning per clip on the selected auto, such as `Path trench-rotation hits blue climb tower at (1.63, 2.87)`, and clears it when the auto changes or the clip goes away.
- Clips on the path being driven are logged under `Trailblazer3/Clips`.

## Robot state machine

- Collect inputs before state transitions.
- Use `getNextState` for transitions, `afterTransition` for entry actions, and `whileInState` for repeated requests.
- Use the routine's `timeout`, which runs on Trailblazer's clock.
- Run the auto state machine before the follower update, as in `Autos`.
- Keep bump tracker arming, cancellation, and shooting readiness in the auto.

## Sending speeds to swerve

- `TrajectoryDriver` is the only place Trailblazer's speeds reach swerve. Each loop, `Autos` or `AutoAlign` calls `update` and then one submit method:
  - `submit`: ramped over the loop, with wheel force feedforwards.
  - `submitDirect`: sent at once, naming the `TrajectoryOwner`. The first loop of autonomous uses `FIRST_ENABLED`, and crossing a bump uses `BUMP`.
- `BUMP` sets the speed across the field to 4 m/s and keeps Trailblazer's sideways and turning speeds. Trailblazer doesn't plan or predict it.
- `Trailblazer3/RequestedFieldSpeeds` is what the follower asked for, and `CommandFieldSpeeds` is what was sent. `Swerve/TrajectoryOwner` and `Swerve/AppliedRequest` say who chose it and what ran.
- Loop timing is split by caller: `Scheduler/Autos/*` and `Scheduler/AutoAlign/*`.

## Teleop use

- Teleop features take the drivetrain with `Swerve.trajectoryRequest()` (`SwerveState.TRAJECTORY`) and give it back with `normalDriveRequest()`. Swerve then applies commands as it does in autonomous.
- Segments are planned on demand. A moving robot is planned from where it will be when the plan is ready: its pose carried forward at its measured speed for as long as the last plan took. A plan that starts more than 2.5 cm or 3° from the robot isn't driven; a new one is planned.
- Auto align starts each segment from the robot's measured speed, not the last command.
- Example: `frc.robot.auto_align.AutoAlign` (operator A, hold to align). Each target (`HubFrontAlign`, `RightTrenchAlign`) is a robot-side routine of segments written with `relativeTo`, run by a state machine like an auto; Trailblazer has nothing specific to align.
- Callers pass `Swerve.trajectoryHeadingOverride()` to `Trailblazer.update`, so Trailblazer follows swerve's aim while scoring or feeding (see [Heading](03-heading-and-rotation.md#aiming)).
