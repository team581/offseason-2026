# Runtime integration

- Implementation: `runtime/Trailblazer`; robot wrappers: `frc.robot.autos.TrailblazerAuto` (autonomous), `frc.robot.autos.TrailblazerDriver` (shared follower tick) and `frc.robot.autos.SegmentPreparer` (off-loop preparation).
- Supply an injected seconds clock, robot spec, calibration, period, and optional field clearance.
- Supported nominal period: 4–20 ms.
- Measurements and output speeds are field-relative.

## Calls

| Call | Effect |
|---|---|
| `activate(segment)` | Start with default clearance |
| `activate(segment, clearance)` | Start with explicit clearance |
| `activateWithoutClearance(segment)` | Start without keepout checks |
| `activate(prepared)` | Install a prepared path; continues the previous command |
| `activateFromMeasured(prepared)` | Install a prepared path mid-motion; first update seeds from measured speeds |
| `update(time, pose, speeds)` | Compute and store the next command |
| `passedMarker(marker)` | Read recorded passage |
| `atGoal()` | Read terminal completion |
| `cancel()` | Clear the segment and command |

## Recovery

- Duplicate timestamps return the cached result.
- Nonfinite measurements return zero and reset command seeding.
- Backward time or a gap over 100 ms triggers missed-tick recovery.
- Off-track error recovers smoothly onto the fixed path using unified cross-track control and velocity re-seeding on sustained collision divergence.
- Cancellation clears markers.

## Robot state machine

- Collect inputs before state transitions.
- Use `getNextState` for transitions, `afterTransition` for entry actions, and `whileInState` for repeated requests.
- Use the injected follower clock for auto timeouts.
- Run the auto state machine before the follower update, as in `Autos`.
- Keep bump tracker arming, cancellation, and shooting readiness in the auto.

## Shared follower tick

- `TrailblazerDriver.drive` is the only place a TB3 command reaches swerve: `update` → command selection (first-tick direct command, bump override, velocity step) → `Swerve.setTrajectoryCommand` → `Trailblazer3/*` telemetry.
- `Autos` and teleop features both call it once per loop, after their own state machine, on one shared `Trailblazer` instance and path executor.
- Loop timing is split by caller: `Scheduler/Autos/*` for autonomous, `Scheduler/AutoAlign/*` for teleop auto align.

## Teleop use

- Teleop features take the drivetrain with `Swerve.trajectoryRequest()` (`SwerveState.TRAJECTORY`) and give it back with `normalDriveRequest()`.
- In `TRAJECTORY`, swerve applies commands exactly as autonomous does: `InterpolatedTrajectoryRequest` with wheel force feedforwards when a velocity step is present, the direct field-centric request otherwise. Autonomous branch conditions are unchanged.
- Segments are planned on demand with `Trailblazer.plan(segment, alliance, pose, fieldSpeeds)` (no disabled precompute). A moving robot is planned from where it will be when the plan is ready: its pose carried forward at its measured speed for as many loops as the last plan took (at least one). A plan that no longer `acceptsStart` the pose (within 2.5 cm and 3°) is not activated; a new one is planned.
- Dynamic goals are cancel + prepare + `activateFromMeasured`; callers log each retarget so in-place goal updates can be measured later.
- Example: `frc.robot.auto_align.AutoAlign` (operator A, hold-to-align).
