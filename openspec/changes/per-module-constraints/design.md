# Design

## Context

See proposal.md for why. What shapes the approach:

- The robot already applies wheel forces as `m·a/4 + (I/Σr²)·α·perp(rᵢ)` (`InterpolatedTrajectoryRequest`). The limits must describe that force, not a different split.
- `VelocityProfiler` is a backward braking pass and a forward acceleration pass over speed² at nodes along the path. `VectorLimiter` projects one loop's velocity onto an intersection of disks. Both shapes stay.
- Heading comes from a schedule over progress (`HeadingSchedule`) or from a time-based trapezoid (`HeadingPlanner.step`).
- The schedule is sampled at projected progress, which can fall up to 0.60 m behind `highWater` after a push.

## Goals / Non-Goals

**Goals:**

- One set of per-module functions on `DrivetrainLimits`, called by the profiler, the limiter, and the audit.
- Closed-form answers instead of bisection wherever the per-module form allows.
- Less code in `trailblazer3/math` than today.

**Non-Goals:**

- A general optimizer. Everything here is interval and disk intersection.
- New `TrailblazerConfig` parameters.

## Decisions

### 1. The per-module model

Units are acceleration (force divided by `m/4`), so `friction` is used as configured. For module `i`, `eᵢ = perp(R(θ)·rᵢ)` and `c = 4·I / (m·Σr²)`:

- Speed: `|v + ω·eᵢ| <= maxWheelSpeed`
- Traction: `|a + c·α·eᵢ| <= friction`
- Motor: `(a + c·α·eᵢ) · direction(v + ω·eᵢ) <= motorAcceleration(|v + ω·eᵢ|)`

Why this force split: it is the one the robot commands, and for a symmetric module layout it is also the split with the smallest worst-wheel force. Alternative: solve for the best split per step. Rejected: the robot would not apply it, and it needs an optimizer.

The `0.12 * omega²` term has no place in this model. It is removed, and the audit plus simulation decide whether anything like it is needed.

### 2. Profiler: allowed path acceleration at a node

At a node with tangent `t`, normal `n`, curvature `κ`, heading `θ`, and heading derivatives `θ'`, `θ''` per meter, write `u = ṡ²` and `x = s̈`:

- `v + ω·eᵢ = (t + θ'·eᵢ)·ṡ`
- `a + c·α·eᵢ = Aᵢ·x + Bᵢ·u`, with `Aᵢ = t + c·θ'·eᵢ` and `Bᵢ = κ·n + c·θ''·eᵢ`

So per module:

- Speed cap: `u <= maxWheelSpeed² / |t + θ'·eᵢ|²`
- Traction: `|Aᵢ·x + Bᵢ·u| <= friction` is a quadratic in `x`, giving `[x⁻, x⁺]`. It has no solution above `u = friction·|Aᵢ| / |Aᵢ × Bᵢ|`, which is the corner and turn speed cap.
- Motor: linear in `x`, an upper bound.
- Braking: `x >= -braking`.

One function returns the intersection over the four modules. The backward pass uses its lower end, the forward pass its upper end, and the node cap comes from the same expressions. This replaces `frictionRoot`, `coupledReach`, `yawCornerCap`, `yawFits`.

Where the heading at a node is not known ahead of time (time-based heading), the same function is called with the estimator's predicted `ω` and `α` as constants and worst-case alignment. That is today's behavior for those nodes, so stage 1 gains in the profile come only from scheduled headings. This is the main reason for stage 2.

Alternative: keep scalar traction and only tighten the alignment factor. Rejected: it keeps two models.

### 3. Limiter: one traction disk per module

In velocity space for one loop, module `i` allows `|vNew - (vPrev - c·α·eᵢ·dt)| <= friction·dt`. `VectorLimiter` adds these four disks next to the four wheel-speed disks it already has and drops the scalar `traction` argument.

### 4. Order each loop: planned turn, translation, heading correction

1. The planned turn is the reference heading motion the profile already paid for. Its `α` sets the disk centers in decision 3.
2. Translation is projected onto those disks.
3. Heading correction (feedback beyond the reference) gets what is left: with the new translation fixed, each module's traction and speed limits are quadratics in `ω`, so the allowed `ω` is an interval in closed form. Command the value in it closest to the wanted `ω`. The interval always contains the planned turn.

This replaces the back-off bisection in `Follower.update` (today heading goes first and translation is re-projected up to 7 more times when it does not fit). A hard heading tolerance right after a hit is more likely to be missed; the disturbance suite measures how often.

Alternative: heading first with exact remainder. Rejected by decision in proposal: staying on the line is what keeps the robot out of keepouts.

### 5. Heading never goes backward

A heading schedule is sampled at `max(progress, highWater)`. If the robot is pushed back, the heading target holds until the robot passes its furthest point again, and the stretch in between needs no rotation, so translation gets everything.

Trade-off: the held heading was clearance-checked at `highWater`, not at the pushed-back position, up to 0.60 m away. The existing `KEEPOUT_VIOLATION` diagnostic still reports it; the disturbance suite includes a push back next to a keepout.

### 6. Steering is a fourth per-module limit

Wheel `i` points along `gᵢ = t + θ'·eᵢ` (decision 2), which depends only on progress. Its steer rate is `dφᵢ/ds · ṡ`, so the limit is a node speed cap: `ṡ <= turnRate / |dφᵢ/ds|`. With no rotation this is today's `turnRate / curvature`. With rotation it is tightest for the wheel whose `|gᵢ|` is smallest. Where `|gᵢ|` passes through zero the wheel reverses drive instead of steering, so the cap uses the direction modulo 180°.

At launch `ṡ = 0`, so a cap cannot express the time the wheels need. Instead:

- `Follower.update` takes the measured module angles.
- On the first loop of a segment, and after a stop, the wait is `max |Δφᵢ| / turnRate` with `Δφᵢ` taken modulo 180°. During the wait the command is the launch direction at near-zero speed and the references do not advance.
- A heading plan over progress starts with `θ' = 0`, so the launch direction is the path tangent for every wheel and matches the wheel alignment autos already do while disabled.

Alternative: add steering to the simulated plant and let feedback absorb it. Rejected: that is the catch-up behavior this is meant to avoid.

No new config. Module angles are a new input, not a tuning value.

### 7. Time-based turns follow the robot, not the reference

`HeadingPlanner.step` today adds P on heading error to the reference rate and clamps the sum to the reference's cruise rate. Two changes:

- The reference cruises below the command cap, so a robot that falls behind can catch up.
- The braking point is worked out from the measured heading and yaw rate, with the same lag lead `track` uses, so the robot is not asked to stop in less angle than it needs.

Alternative: only add a yaw-rate damping term. Rejected as the whole fix: it reduces the overshoot but still brakes for the reference.

Yaw rate here must be the gyro's. Today's measured yaw rate comes from wheel speeds, which read wrong when wheels slip.

### 8. Stages

- Stage 1: decisions 1–7, both heading modes kept. The steering cap is exact only where heading is known over progress; elsewhere it uses the estimator's predicted rotation.
- Stage 2: headings that turn while moving become schedules over progress, so every node has a known heading. `RotationBudgetEstimator`, `rotationSpeed`, `rotationAccel` are deleted. Turn-in-place stays time-based. Adopted only if the disturbance suite is no worse than stage 1.

Margins (`0.91`, `0.85`) and the separate braking cap keep their values through both stages.

### 9. Verification

- Audit: a test helper that takes two consecutive commands, the heading, and `dt`, and checks decision 1 for each module. It runs on every step of the `TrailblazerTest` plants and on preview trajectories.
- Comparison: `tools/compare_tb3.py` gains a fixed disturbance set per auto and reports finish time, worst cross-track error, tolerance misses, and minimum clearance.
- Rotation test: the Dec 1 run (see proposal.md, Evidence) is the reference case. A test runs the same segment on the lagged plant and on a plant with the robot's slower yaw spin-up, and checks overshoot against the heading tolerance.
- End to end: `comp-bot` gets `wpi.sim.addWebsocketsServer()`, with the GUI turned off by a Gradle property for headless runs. `wpilib-simulator` enables autonomous and waits for the end; the WPILOG gives finish time and tracking with the real swerve request and module control in the loop.

## Risks / Trade-offs

- [The audit uses the same functions it checks] → It proves the profiler, limiter, and follower together obey the model, not that the model is right. The model's friction number still needs carpet.
- [Evaluating the interval at one end of a 5 cm step is slightly off from today's implicit `frictionRoot`] → The audit catches any step over the limit; shrink the step or evaluate both ends if it does.
- [The preview plant has no steering, so it cannot show a steering lag] → The audit checks the steer limit on commands; the headless CTRE simulation has steer motors and is where the lag itself shows.
- [Waiting for wheels adds time at launch] → It is time the robot already loses; the comparison shows whether finish time moves.
- [No simulation here models wheel slip] → See proposal open question 3.
- [Tests pin the fixed rotation shares] → Rewrite them to assert the per-module limits and the tolerances, not the old numbers.
- [More per-node math on the robot] → Four modules, closed form, no iteration. Measure loop time in the headless run.

## Open Questions

- Why the robot's yaw spin-up at launch is so much slower than the plant. One candidate: translation and rotation together asked each module for more than traction, which the per-module limits would prevent. Check in the audit of the Dec 1 commands.
- Why `Swerve/ModuleStates` and `ModuleTargets` are about 0.45 s out of step with other entries in the Dec 1 log. Fix or account for it before using module data as evidence.
- What caused the second heading swing under braking on Dec 1: real yaw with slipping wheels, or vision. The raw Pigeon signal in the `.hoot` file or the session video settles it.

- How the headless run selects an auto. The chooser is on NetworkTables, which `wpilib-simulator` does not set; a default-auto override for simulation may be needed.
- Whether the CTRE simulation models slip. Check before relying on it for anything but timing.

## As built (Dec 7)

- Steering limit uses `steerRate` (half the steer motor's free speed), a new derived field. `turnRate` stays the lag-based cap on how fast the path direction changes; using it for wheels slowed every corner.
- The limiter drops the steering half-planes only when nothing else fits and the turn is already held (`omega == previousOmega`). At crawl speed a turn-rate change can point the wheel cone away from every traction disk.
- The limiter weighs sideways error 3× speed error and also tries points along the desired direction. Plain nearest-point projection turned the velocity off the line when module disks were offset by a fast turn (rotation auto cross-track 1 mm → 6 mm).
- `HeadingPlanner.step` brakes with a lead of `1.5 * lag + dt / 2`, not the `2 * lag` that `track` uses. With 2 lags `laggedDriveDoesNotSwingWideOutOfACorner` swung 5.04 mm (limit 5 mm, baseline 3.94 mm); with 1 lag `RightTrenchAuto` was slower and overshot more.
- Planned turn: the heading command with its acceleration capped at the profile's reserve, `max(spatial ? |α_ref| : 0, rotationAccel(budget speed))`. Letting a heading outside its tolerance take the full command was tried for the vision heading jump and made more runs worse.
- Stage 2: every fixed heading is a heading over progress (kept). Deleting `RotationBudgetEstimator`, `rotationSpeed`, and `rotationAccel` was reverted (see measurements.md); facing travel, facing a point, and turning in place still use them.
- Launch wait divides by `steerRate`, not `turnRate`, for the same reason as the steering limit.

