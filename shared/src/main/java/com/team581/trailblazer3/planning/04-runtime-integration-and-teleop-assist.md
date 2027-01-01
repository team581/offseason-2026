# Runtime integration

- Implementation: `Trailblazer`. Robot wrappers: `frc.robot.autos.TrailblazerAuto` (autos), `frc.robot.auto_align.AlignRoutine` (auto align), and `frc.robot.autos.TrajectoryDriver` (sends speeds to swerve for both).
- Give it the robot's `TrailblazerConfig`, the field clearance, and a seconds clock. The field is used only to report clips and keepout entries; planning and following never read it.
- Measurements and output speeds are field-relative.
- For the whole flow, see [the diagram](README.md).

## Calls

| Call | Effect |
|---|---|
| `driveFrom(segment, alliance, pose, speeds)` | Drive from however the robot is moving, starting this loop; says `READY`, `PLANNING`, or `FAILED` |
| `plan(segment, alliance, pose)` | Plan ahead on the background thread, for a robot standing still |
| `planInOrder(segments, alliance, start)` | Plan an auto's segments, each from where the last one ends |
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
- Segments are planned on demand, and the robot never waits for one. `driveFrom` starts [turning its velocity toward the first point](02-velocity-profiler-and-limits.md#starting-while-moving) in the same loop, and the path is planned from where that ends. How long planning takes doesn't change where the robot goes.
- `update` switches to the path once it is planned and the robot is within 12 cm of it. If something pushed the robot further off, it starts over from how it moves then.
- A plan made ahead of time is used only if it starts within 2.5 cm and 3° of the robot and the robot isn't moving more than 0.3 m/s across it or away from it.
- Example: `frc.robot.auto_align.AutoAlign` (operator A, hold to align). Each target (`HubFrontAlign`, `RightTrenchAlign`) is a robot-side routine of segments written with `relativeTo`, run by a state machine like an auto; Trailblazer has nothing specific to align.
- Callers pass `Swerve.trajectoryHeadingOverride()` to `Trailblazer.update`, so Trailblazer follows swerve's aim while scoring or feeding (see [Heading](03-heading-and-rotation.md#aiming)).

## Logs

- `Autos/Step`: auto state. `Autos/AtExpectedStartPose`: within 0.25 m and 15° of the start.
- `Trailblazer3/Status`, `Diagnostic`, `LimitingFactor`: what the follower is doing and why it is slow.
  `MODULE_SPEED` and `MOTOR_ACCELERATION` mean a single module is at its limit.
- `Trailblazer3/CommandedSpeed` vs `MeasuredSpeed`: tracking.
- `Trailblazer3/PlannedPath` and `TargetPose`: the path and where on it the robot should be.
  `PlannedSpeeds` has the speed planned at each of the path's poses when it's driven from rest, and `PlannedTopSpeed` the
  most the robot may go on it, both in m/s. The Path extension for Studio draws all of it on a field: it's in [dog-park-sandbox](https://github.com/team581/dog-park-sandbox/tree/main/tools/studio-path).
- `Trailblazer3/Timing/*`: seconds from asking for a segment to its plan being ready, first command,
  first movement, reaching the finish, settling, and finishing. `Timing/Segment` is its name.
  `FINISH_REACHED` is crossing the last point; `COMPLETED` is after settling there.
- `Trailblazer3/RequestedFieldSpeeds`: what Trailblazer asked for. `CommandFieldSpeeds`: what was sent.
  They differ while crossing a bump, which sets the speed across the field itself.
- `Swerve/TrajectoryOwner`: who chose those speeds: `INTERPOLATED`, `DIRECT`, `FIRST_ENABLED`, `BUMP`, or
  `NONE`. `Swerve/AppliedRequest` is what swerve ran; `AIM` means swerve turned the robot itself.
- `Trailblazer3/Prediction/*`: where the robot was expected to be 0.1 s ago, and how wrong that was.
  `Position/HeadingError` use the wheels and `ChassisPosition/HeadingError` don't. Nothing drives from
  these. `Source` is `CHASSIS` when the wheels weren't measured. Ignore it while crossing a bump.
- `AutoAlign/Route`, `WaitingFor`, `Failure`: the segment being driven, what align is waiting for, and
  why it gave up.
- `Trailblazer3/Clips`: what the current planned path hits, if anything, such as
  `blue climb tower at (1.63, 2.87), 9 cm deep` (field coordinates for the alliance being driven).
  `Trailblazer3/KeepoutViolation`: the measured pose is inside an obstacle while driving.
