# Per-module constraints for Trailblazer 3

## Why

Trailblazer 3 checks wheel speed per module, but splits traction between translation and rotation with whole-drivebase scalars and fixed shares. That split is cautious in most directions and is the last part of the limit math that is not per module. There is no robot time until alpha bot in January, so the model has to be right and checkable in simulation now.

## What exists today

- Per module already: wheel speed in `VectorLimiter` (one disk per module) and in `HeadingSchedule.constrain`.
- Not per module:
  - `DrivetrainLimits.availableTraction`: `friction - moduleRadius * hypot(inertiaShare * alpha, 0.12 * omega²)`. Subtracting magnitudes assumes rotation force and translation force point the same way on some module. That is only true for some directions of travel.
  - `DrivetrainLimits.rotationSpeed` / `rotationAccel`: above 0.5 m/s rotation gets a fixed 45% of wheel speed and 40% of traction, whatever the path needs.
  - `RotationBudgetEstimator`: reserves wheel speed as `maxWheelSpeed - omega * moduleRadius` and `maxWheelSpeed / (1 + |dθ/ds| * moduleRadius)`, again worst-case alignment.
  - `DrivetrainLimits.motorAcceleration`: one curve from chassis speed, although each wheel runs at its own speed while turning.
- `InterpolatedTrajectoryRequest` already sends each wheel `m·a/4 + (I/Σr²)·α·perp(rᵢ)`. The constraints should limit that same force, per wheel.

## Evidence: Dec 1 rotation test

"Post Right Trench Line Rotation Test" (3 m strafe, 180° turn, stop), log `2026/2026-12-01/18-21-20`, enabled at 1004.70 s, against the preview sim on red:

| | Robot | Preview sim |
|---|---|---|
| Heading reaches 180° | 1.28 s, 2.0 m in | 1.06 s, 1.8 m in |
| Overshoot | 8° | 5° |
| Second swing while braking | to 200° | none |
| During the turn | 3.98 rad/s, 1.99 m/s | 3.98 rad/s, 1.99 m/s |

- Early turn: the time-based turn starts at once and runs at the fixed 45% share. Translation is held to 1.99 m/s until it finishes.
- Overshoot: the heading command is capped at the reference's own cruise rate, so angle lost in spin-up is never recovered, and the end of the turn is braked for the reference, not the robot. On the robot the reference reached 180° with the robot at 162.5° and still turning at 3.3–3.9 rad/s.
- Sim shows both because both are planner behavior. The robot is worse because its yaw spin-up while launching was far slower than the sim plant, and its loop ran at a 32 ms median (up to 100 ms).
- Steering: mid-turn, the slowest module (0.4–0.9 m/s) was 16–18° behind its steer target and running at about twice its target speed. The module entries in this log are about 0.45 s out of step with the rest, so this is not yet lined up against the heading error.
- The second swing is not explained. Logged heading is the pose estimate (gyro plus vision) and logged yaw rate is from wheel speeds; they disagree for 0.26 s under braking.

## What Changes

One model, used everywhere a limit is needed. For module `i` at `rᵢ` (rotated to the field):

- Speed: `|v + ω·perp(rᵢ)| <= maxWheelSpeed`
- Traction: `|a + c·α·perp(rᵢ)| <= friction`, with `c = 4·I / (m·Σr²)` (today's `inertiaShare`)
- Motor: the part of that force along the wheel's rolling direction `<=` the motor curve at that wheel's speed
- Steering: the wheel's direction is the direction of `v + ω·perp(rᵢ)`, and it can only change as fast as the steer motor allows (`turnRate`, already derived from the steer motor and gearing)

Along a path with a heading plan, `v`, `ω`, `a`, `α` are all functions of progress `s`, speed² `u`, and path acceleration `s̈`. Each module's traction limit becomes a quadratic in `s̈` and its motor limit a line, so the allowed `s̈` at a node is an interval found in closed form. The existing backward/forward passes keep their structure and ask for that interval.

- `VelocityProfiler`: replace `frictionRoot`, `coupledReach`, `yawCornerCap`, `yawFits` and their bisections with the per-module interval.
- `VectorLimiter`: replace the single traction disk with one disk per module, centered at `previous - c·α·perp(rᵢ)·dt`. It already intersects N disks. The scalar `traction` argument goes away.
- `DrivetrainLimits`: remove `availableTraction`, `rotationSpeed`, `rotationAccel`, and the `0.12 * omega²` term unless simulation shows it is needed. Add the per-module functions.
- `RotationBudgetEstimator`: stops doing budget arithmetic. Whether it is deleted depends on open question 1.
- `Follower`: the bisection that backs off `omega` when the limiter is infeasible (lines 835–916) should shrink or go, since translation is given the exact remainder.
- Steering in the profile: along a path the wheel direction depends only on progress, so each module's steer limit is a speed cap at each node. This replaces today's `turnRate / curvature` cap, which ignores rotation. The wheel nearest the center of rotation is the one that matters: it moves slowly and its direction sweeps fastest.
- Steering at launch: Trailblazer takes the measured module angles as an input. If the wheels are not pointing where the first step needs them, the reference waits for the time they need to get there instead of starting and catching up.
- `TrailblazerConfig`: no new parameters. Mass, inertia, module positions, friction, and the motor model are enough.
- Time-based turns (`HeadingPlanner.step`): keep room to catch up to the reference and brake from the robot's measured heading and yaw rate. This applies in both stages; after stage 2 it covers turn-in-place only.
- Log raw gyro yaw and yaw rate next to the pose heading and the wheel-based rate.
- Verification: run comp-bot autos headless with `wpilib-simulator`, read the WPILOG, and audit every commanded step against the per-module limits.

Size of the gain, comp bot numbers (`c ≈ 0.51`, module radius 0.41 m): at today's rotation share, translation gets 0–12% more acceleration and 0–14% more speed while turning, depending on travel direction relative to the modules. Straight lines without rotation do not change. Removing the fixed shares may give more; that needs measuring, not guessing.

## Acceptance

Before numbers are in measurements.md. The after numbers go in the same file.

- Translation path geometry is identical (`PathBuilder` untouched).
- `tools/compare_tb3.py`: no auto on either alliance is slower; position and heading tolerances and keepout clearance still pass.
- Every commanded step in the comparison runs passes the per-module audit, including steering.
- Rotation test: in the preview and the headless run, heading overshoot stays inside the goal's heading tolerance, and the turn no longer finishes with translation held below what the modules allow.
- Disturbance suite: each auto is also run with a fixed set of preview disturbances (push along the path, push across it, spin, vision position jump, vision heading jump). Finish time, worst cross-track error, tolerance misses, and minimum keepout clearance are no worse than before.
- `:shared:test` and `:comp-bot:test --tests 'frc.robot.autos.*'` pass.
- Net line count in `trailblazer3/math` does not grow.

## Not in this change

- Weight transfer between wheels. It is real, but needs center-of-mass height, which is a new parameter.
- Changing path shape or choosing headings by optimization (Choreo-style).
- Old `trailblazer` package.

## Open questions

1. **Heading while moving.** Per-module math gives the exact set of feasible `(a, α)`. It does not say who gets priority. When heading is a function of progress (today: only fixed headings with explicit tolerance), the profiler answers that optimally by itself. Other headings use a time-based trapezoid, and the profiler has to guess future `ω` and `α` (`RotationBudgetEstimator`).
   - Recommended: stage 1 keeps both heading modes and swaps the arithmetic. Stage 2 makes every heading that turns while moving a function of progress, which deletes `RotationBudgetEstimator` and the fixed shares. Turn-in-place (hard gates, settling at a stop) stays time-based.
   - Decided by: whichever recovers best from hits and vision jumps. Stage 2 is adopted only if the disturbance suite is no worse than stage 1.
   - Expectation, to be measured: heading by progress is better for position disturbances, because the heading target follows where the robot actually is and was clearance-checked at that position. It is no better for heading disturbances; neither mode plans the recovery turn ahead of time.
   - Either way, a recovery turn is not in the speed profile. Decided: translation first. Each loop the order is planned turn (already in the profile), then translation, then heading correction with whatever each module has left.
2. **Safety margins.** `0.91` wheel speed, `0.85` lateral, `0.85` max ω and α. Recommended: keep them through stage 1 so before/after is a fair comparison, then test each one alone.
3. **What simulation can prove.** Neither the preview plant (first-order lag on chassis speed) nor, as far as I can tell, the CTRE sim behind `simulateJava` models wheel slip. They will follow an infeasible command. So sim proves timing, tracking, and that the planner obeys its own model; it cannot prove the friction number. Options: audit only, or also saturate wheel force in the preview plant so an over-demand shows up as a missed tolerance. Recommended: audit first, decide on the plant after seeing `wpilib-simulator` results.
4. **Braking.** `maxBrakingDeceleration` (6.0) is separate from `frictionLimit` (8.5). Recommended: keep it as a cap on path deceleration alongside the per-module traction limit.

## Capabilities

### New Capabilities

- `trailblazer-module-limits`: the per-module speed, traction, and motor limits and where they are enforced.
- `trailblazer-sim-verification`: headless simulation runs and the per-module audit of commanded motion.

### Modified Capabilities

None. `openspec/specs` is empty.

## Impact

- `shared/src/main/java/com/team581/trailblazer3/math`: `DrivetrainLimits`, `VelocityProfiler`, `VectorLimiter`, `RotationBudgetEstimator`, `HeadingSchedule`, `HeadingPlanner`, `Follower`.
- `shared/src/test/java/com/team581/trailblazer3/TrailblazerTest.java`: tests that pin rotation-share behavior will move.
- `comp-bot/build.gradle`: WebSocket sim server, GUI off for headless runs.
- `shared/.../trailblazer3/planning/02` and `03`, `docs/writing-autos-tb3.md`.
- Logged limits under `Trailblazer3/*` lose the removed fields.
