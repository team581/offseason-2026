# Tasks

## 1. Baseline and verification tools

- [x] 1.1 Record the baseline for every auto, alliance, and robot on the current commit; verify `measurements.md` and `measurements-before.json` hold the numbers
- [x] 1.1a Make `tools/compare_tb3.py` report all three robots and the metrics in `measurements.md`, record errors instead of stopping, and fail on a regression; verify it reproduces `measurements-before.json` on the baseline commit
- [x] 1.2 Add the fixed disturbance set and the four metrics to `tools/compare_tb3.py`; verify a deliberately slowed auto is reported
- [ ] 1.3 Enable the WebSocket sim server in `comp-bot/build.gradle` with a Gradle property that turns the GUI off; verify `wpilib-simulator status` connects
- [ ] 1.4 Find how a headless run selects an auto and run one comp-bot auto end to end with `wpilib-simulator`; verify a WPILOG with `Trailblazer3/*` is written, and record whether the CTRE sim models slip
- [ ] 1.5 Document the headless run in `docs/integration-testing.md`; verify the commands run as written
- [ ] 1.6 Log raw gyro yaw and yaw rate, and feed gyro yaw rate to Trailblazer as measured yaw rate; verify the entries appear in a sim WPILOG and `:comp-bot:test` passes
- [x] 1.7 Add a test that runs the Dec 1 rotation segment on the lagged plant and on a slow-yaw plant and records overshoot; verify it reproduces about 5° on the lagged plant today — lagged plant: 5.1° before, 0.0° after; slow-yaw plant (yaw lag 3×): did not settle before, 4.3° after (`TrailblazerTrenchRotationAutoTest`)
- [ ] 1.8 Audit the Dec 1 commanded steps against the per-module limits once 2.2 exists; verify the result is recorded in design.md under the launch spin-up question
- [ ] 1.9 Find why module state entries are about 0.45 s out of step in the Dec 1 log, then line up steer error against heading error for that run; verify the result is recorded in design.md

## 2. Per-module model

- [x] 2.1 Add the per-module speed, traction, motor, and steer rate functions to `DrivetrainLimits`; verify unit tests for pure translation, pure rotation, and axis versus diagonal travel
- [x] 2.2 Add the audit helper to the test sources and run it over the existing `TrailblazerTest` plants; verify it passes on current behavior or lists where today's commands exceed the model
- [x] 2.3 Update `planning/02-velocity-profiler-and-limits.md` to state the model; verify it matches the code

## 3. Limiter and loop order

- [x] 3.1 Replace the traction disk in `VectorLimiter` with one per module and remove the `traction` argument; verify `:shared:test` and the audit
- [x] 3.2 Replace the omega back-off bisection in `Follower.update` with the closed-form heading interval (planned turn, translation, heading correction); verify the rotation-jump test and the audit
- [x] 3.3 Sample heading schedules at `max(progress, highWater)`; verify a new test that pushes the robot back mid-turn and sees the heading target hold
- [ ] 3.4 Change `HeadingPlanner.step` per design decision 6; verify the rotation test from 1.7 stays inside the heading tolerance on both plants — partly: inside tolerance on the lagged plant, 4.3° on the slow-yaw plant (2° tolerance). Brake lead is 1.5 lags, not the 2 `track` uses: 2 lags missed `laggedDriveDoesNotSwingWideOutOfACorner`, 1 lag slowed `RightTrenchAuto`. Needs gyro yaw rate (1.6) to brake for the yaw the robot really has
- [x] 3.5 Pass measured module angles into `Follower.update` from `Autos` and the preview, and hold the references for the alignment time at launch (design decision 6); verify tests for wheels aligned and wheels 90° off — preview passes no angles (it has no wheel model), so preview runs are unchanged
- [ ] 3.6 Run the comparison and disturbance suite; verify no auto is slower or recovers worse than baseline — not met in full: 4 of 216 disturbed runs worse; see measurements.md

## 4. Profiler

- [x] 4.1 Add the allowed path acceleration interval and node speed caps from design decisions 2 and 6, replacing the `turnRate / curvature` cap; verify unit tests against hand-worked straight, corner, and turning cases
- [x] 4.2 Use it in the backward and forward passes and delete `frictionRoot`, `coupledReach`, `yawCornerCap`, `yawFits`; verify `:shared:test` and the audit
- [x] 4.3 Remove `availableTraction` and the `0.12 * omega²` term; reduce `RotationBudgetEstimator` to predicting rotation at a node; verify the audit and comparison
- [ ] 4.4 Rewrite tests that pin the fixed rotation shares to assert limits and tolerances; verify `:shared:test` and `:comp-bot:test --tests 'frc.robot.autos.*'` — no test pinned the shares once the shares stayed (6.2 reverted); all tests pass
- [x] 4.5 Update `planning/03-heading-and-rotation.md` and `docs/writing-autos-tb3.md`; verify they match the code

## 5. Stage 1 check

- [ ] 5.1 Run the comparison, disturbance suite, and headless run; verify every acceptance item in proposal.md and fill "After stage 1" in `measurements.md` with the change in every metric — comparison and disturbance suite done; headless run not done (1.3–1.6)
- [x] 5.2 Count lines in `trailblazer3/math` before and after; verify the count did not grow — 3202 → 3564 lines; did not meet "not grow"

## 6. Stage 2: headings over progress

- [x] 6.1 Build a heading schedule for every heading that turns while moving; verify existing heading tests and both alliances
- [ ] 6.2 Delete `RotationBudgetEstimator`, `rotationSpeed`, `rotationAccel`; verify `:shared:test` and the audit — tried and reverted: see measurements.md "After stage 2"
- [x] 6.3 Run the comparison and disturbance suite against stage 1 and fill "After stage 2" in `measurements.md`; verify it is no worse, or revert group 6 and record why — 6.1 kept, 6.2 reverted
- [ ] 6.4 Update the planning docs for the single heading mode; verify they match the code
