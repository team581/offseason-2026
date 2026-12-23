# Trailblazer 3 change plan

**Target** · [team581/offseason-2026 at 534bee6](https://github.com/team581/offseason-2026/tree/534bee6e1a7570dab2856a96ada72433c84c473b) · shared TB3, comp-bot, preview and tests  
**Status** · Design for implementation. The numerical acceptance criteria below are proposed engineering targets. No robot changes have been deployed.

## 1 · What a good run looks like

Use the [post-trench test](#sources) as the reference. The robot strafes 3 m, turns 180° counterclockwise along the way and finishes both movements together. A hub alignment with the same geometry, constraints and initial state should produce the same commands, regardless of how its coordinates were authored or when the path was prepared.

**Optimize elapsed time to a valid finish.** On ordinary moving legs, spread yaw across the translation and aim for one arrival time. Avoid a spin at the beginning, a crawl at the end and any artificial hold that makes two timestamps agree. A higher peak translation speed can lose time if it leaves rotation to finish after the stop. A perfectly synchronized curve can also lose time if its middle demands too much yaw. Measure both.

| Decision | Intended effect |
|---|---|
| One joint motion reference, one follower, one set of module constraints | Every autonomous, align and recovery segment gets the same physics. Authors cannot accidentally choose a different controller. |
| Use measured wheel orientation and signed wheel speed | Predict the force and torque available now and as the modules turn. Keep sending normal motion requests from the first eligible tick. |
| Preserve authored geometry, turn direction, heading deadlines, mechanism interlocks, handoffs and physical limits | Never improve a benchmark by cutting a corner, relaxing the intended finish, or masking a failure. |
| Keep expected motion distinct from drive demand | A useful command may point farther ahead than the modules can achieve this tick. Let the wheels steer under that command and predict the resulting motion honestly. |
| Keep the existing drive output contract | No pre-alignment request, wheel pointing, creep, readiness threshold, alignment timer, new swerve owner or waiting for angle data. No extra hardware output. |

Directed turns constrain the sign. An explicit early heading deadline or live aim can legitimately finish yaw early. A zero-distance turn needs elapsed time with no translation. A moving finish means crossing with velocity, without stop dwell. Do not apply the ordinary stop synchronization metric to those exceptions.

## 2 · Evidence behind the changes

### Two interpretations of the same stop

[Goal.java L82–120](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Goal.java#L82-L120) stores the stop angle in the pose. [HeadingSchedule.java L16–60](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/HeadingSchedule.java#L16-L60) skips the null heading field. [Follower.java L235–240](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L235-L240) recovers that angle later. Adding a direction via [AutoSegment.java L168–183](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/AutoSegment.java#L168-L183) creates a heading, changing the control calculation as a side effect. The selection happens at [Follower.java L706–791](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L706-L791). The two calculations feed different reservations into [Follower.java L1198–1220](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L1198-L1220).

An isolated Java check of builder and schedule code with synthetic anchors and dependency stand-ins reproduced zero schedules for a plain stop and one for the same angle supplied explicitly. Initializing the stop heading from the pose made the schedule counts agree. Preserve the current single-anchor cubic as a baseline. At 0, 25, 50, 75 and 100% of the post-trench distance, its relative reference turn is 0°, 28.125°, 90°, 151.875° and 180°. That is a reference curve, not a measurement of the real robot.

### Why the first few ticks are special

- [Swerve.java L703–708](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/swerve/Swerve.java#L703-L708) already samples the drivetrain. The module states are available there. [Trailblazer.java L400–418](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Trailblazer.java#L400-L418) passes pose, chassis speeds and optional aim into the follower. A stationary chassis cannot tell the planner where any module points.
- [DrivetrainLimits.java L226–249](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/DrivetrainLimits.java#L226-L249) derives steering direction from wheel velocity and skips its cone below 0.05 m/s. [ModuleAudit.java L59–65](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/preview/ModuleAudit.java#L59-L65) also needs appreciable wheel speed on both ends to check direction. [VectorLimiter.java L153–168](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/VectorLimiter.java#L153-L168) can drop the steering constraint when the held-turn solve fails. A clean command audit alone cannot establish realistic startup motion.
- [SwervePlant.java L46–62](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/preview/SwervePlant.java#L46-L62) starts with zero angles unless seeded. Its model limits steering, projects velocity onto the achieved wheel axis and fits chassis motion from all four wheels. It assumes no slip. The steering rate comes from a motor model in [DrivetrainLimits.java L82–104](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/DrivetrainLimits.java#L82-L104). The response must be checked against the robot.

**Sensitivity experiment.** I ran the repository's SwervePlant stepping code in isolation with stand-ins for external types and limits. The test used 581 module locations, 55 ms drive lag, 20 ms ticks, zero initial speed and exactly the same 0.30 rad/s pure-yaw request. The motor acceleration bound was inactive. These steering increments are illustrative sweeps, not measured steering performance.

| Available steer in 20 ms | First-tick yaw rate, wheels forward | First-tick yaw rate, wheels tangent to turn |
|---|---:|---:|
| 15° | 0.0712 rad/s | 0.0915 rad/s |
| 30° | 0.0868 rad/s | 0.0915 rad/s |
| 45° | 0.0915 rad/s | 0.0915 rad/s |

This tests sensitivity to initial conditions. It does not measure elapsed time saved by pre-alignment. A universal delay would penalize the third case for no benefit. For simultaneous strafe and rotation, the right direction is the sum of both velocities at each module. A pure-turn arrangement can be worse for a particular combined move.

## 3 · Build the change in this order

### Change 1 — Record what happens before changing commands

1. Pin current auto and live-start preview results to the revision above. Keep the existing baseline file untouched. Record robot profile, drivetrain config, alliance, initial full state, route, disturbances, loop period, command owner and warm/cold planner state with each case.
2. Add a paired regression for the post-trench segment and an equivalent align segment. Use identical initial pose, yaw rate, module states and timing. Compare pose-only, repeated equal angle, direction modifier with matching shortest direction, relative frame and absolute frame. For the ±180° tie, explicitly request the same direction in both or use 170° for the shortest-turn comparison. Record today's failure before fixing it.
3. Record request, plan ready, first usable drive tick, first actual movement, XY settled, yaw settled, finish crossing, final dwell complete and handoff times. Compare **request to completion** as well as driving time. A plan that hides a delay before starting should lose.
4. Capture the intended reference, predicted motion, requested speeds, speeds actually submitted to swerve and measured result with a common timestamp. Use existing logging and preview channels. Record module azimuth, signed speed, gyro rate, voltage and actual command ownership. Reuse existing samples and bound logging overhead. No additional drive output.
5. Verify [Autos.java L72–94](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/autos/Autos.java#L72-L94), [Swerve.java L464–513](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/swerve/Swerve.java#L464-L513) and [InterpolatedTrajectoryRequest.java L301–317](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/swerve/InterpolatedTrajectoryRequest.java#L301-L317) against preview. Auto can bypass interpolation on the first enabled tick, a bump can rewrite field X, and score/feed can use a separate swerve heading request. Preview steps a command in [PreviewSim.java L482–492](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/preview/PreviewSim.java#L482-L492). Establish these differences before attributing every mismatch to steering.

**Exit** · Reproduce the rotation discrepancy and identify whether error first appears in the reference, requested command, actual drive submission or plant response.

### Change 2 — Make headings unambiguous

- Resolve every goal once when building the segment. A pose supplies position and a fixed heading. An intermediate translation supplies position only. A final stop needs a defined heading. Migrate current translation-only stops to their intended pose before enforcing this rule. Resolve relative placement and alliance transformation exactly once.
- Keep turn direction, gate, tolerance and offset as independent properties. An angle change must preserve them. Fix the legacy order bug where `clockwise().face(180)` resets the direction. Detect ambiguous legacy calls during migration and review their intended direction.
- Have the schedule, final pose, preview, path chaining, clip checker and diagnostics consume the same resolved goals. Delete the follower's stop fallback and duplicate endpoint logic. At [Follower.java L142–159](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L142-L159) explicitly distinguish through-point passage checks from terminal settle checks. Giving a stop a heading must not add a through-point miss.
- Verify that plain stops now rotate over progress, ordinary through points do not create surprise rotations, mirrored turns remain correct and the post-trench baseline is unchanged. This fix removes the authoring discrepancy. Change 4 removes the second control calculation.

### Change 3 — Predict module response without changing the output

**Acquire actual initial conditions.** At the existing swerve input read, take a timestamped value snapshot of four robot-relative azimuths and signed wheel speeds, chassis speeds and yaw rate. Validate module order against hardware and config (FL, FR, BL, BR), units, timebase and freshness. Copy scalar values from the vendor state. Do not share its mutable arrays with a worker. Preserve measured steering rate if available and reliable. Do not infer angle from zero speed.

**Prepare once, initialize late.** Keep path geometry, heading anchors, static profile nodes and nominal clips on the existing single worker. Bind the freshest module state at the first actual drive update, even if the segment was installed while disabled. Refresh the estimate from measurements each tick. For queued segments, propagate the predicted exit state into the next prediction and replace it with measured state at handoff. Do not reset wheels at a stop, on a localization correction or at an align wait point. A new module angle alone must never invalidate a cached path, enqueue a full rebuild or block driving.

**Model a short interval.** Start with a bounded prediction over the first few control intervals, with duration chosen from measured steering transients. Use the same equations throughout the segment, particularly around reversals and near-zero wheel speeds. Precompute reusable geometry and bound the work per tick.

1. Transform candidate field velocity into robot coordinates. At module position `(xᵢ, yᵢ)`, the requested wheel vector is `(vₓ − ωyᵢ, vᵧ + ωxᵢ)`. Preserve the module's axis at tiny speed. Resolve the equivalent 180° wheel reversal with signed speed, matching the vendor behavior near a 90° tie.
2. Predict how far azimuth and wheel speed can move during the interval. Start with measured steer response, drive lag and motor limits. Account for interpolation and force feedforward where active. Check whether a steer acceleration or voltage term improves held-out data before adding it.
3. Estimate achieved wheel motion along the reachable axis. Fit the chassis response from all four wheels. Check force and torque consistency against traction, motor current and inertia. A wheel's yaw contribution depends on `xᵢ Fᵧ − yᵢ Fₓ`. Opposing forward wheel forces can already create yaw. A single worst-angle multiplier would discard that capability.
4. Use the response to predict progress, yaw rate and remaining turn demand. Keep the distinction between requested and attainable vectors. Never clamp a stationary wheel's requested direction to an empty cone or demand perfect alignment before acceleration. Preserve hard motor, traction and safety limits. Avoid charging the same lag once in the predictor and again in feedback.
5. With stale, invalid or absent angles, retain the last trustworthy estimate propagated over a bounded age, then use the existing chassis-based estimate with uncertainty flagged. Keep the same controller. Treat invalid chassis measurements under the existing safe-stop rules.

**Exit** · Run the predictor on recorded commands and in preview first. Commands must remain identical with prediction enabled for observation only. Require improved early pose and yaw prediction on unseen runs before using it to alter timing. Keep the simulated plant independently parameterized so the predictor cannot pass simply by testing against itself.

### Change 4 — Plan and follow translation and rotation together

**Reference.** Retain PathBuilder geometry and the existing smooth heading curve as the first candidate. Represent the remaining motion as ordered samples of time, distance, field pose, velocity and acceleration, including unwrapped yaw, yaw rate and yaw acceleration. Distance and heading share a timeline. A turn in place occupies time at constant distance. An ordinary stop has a shared terminal time with zero translation and yaw rates. A live aim changes the remaining heading target from the current state. Neither needs a second control law.

**Timing.** Extend the current forward/backward profile in [VelocityProfiler.java L241–305](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/VelocityProfiler.java#L241-L305). On a translating interval use `ω = θ′(s) v` and `α = θ″(s) v² + θ′(s) a`. Evaluate the combined wheel velocity and force at each module with the actual heading. Use the same constrained time samples for zero-distance intervals without division by speed. Preserve limits on braking and curvature. Preserve markers, hard gates and terminal rates. Preserve measured nonzero entry velocities, including yaw at moving handoffs.

**Search for a faster feasible schedule.** First time the baseline curve. Where a module binds, try a bounded adjustment of heading slopes or intermediate yaw samples within authored tolerances. Move yaw demand to portions with spare steering or traction capacity before reducing translation. Recompute reachable speeds and downstream braking. Include the unmodified feasible solution among candidates. Prefer the shortest valid completion, then close synchronization and smoothness. Check intermediate samples for peak violations. Do not claim global optimality from this bounded search.

**Handle startup and disturbances.** Use the measured module response to refine the near-term prediction. If yaw lags at entry, keep translating when the rest of the leg still has enough turn capacity. If necessary redistribute yaw earlier or later, then reduce translation only as much as a real limit requires. Compare against the same route with unconstrained initial steering in analysis to identify the actual time cost. Use measured progress and remaining reachability to retime the reference after a shove. Do not unwind completed heading anchors, replay markers, teleport back to a clock sample or stretch an artificial final hold. Preserve safe braking and report when the requested arrival is physically unreachable.

**Every robot loop (nominally 20 ms).** Run the same follower for autonomous paths, auto align and turns in place. Use the latest measured state to correct translation and rotation together. Apply the module limits to the combined demand, perform the final safety check and send one chassis speed command with its velocity step. Consolidate the independent rotation reserve, worst-case subtraction and feedback correction so the same wheel capability is never spent or withheld twice. Remove the `HeadingPlanner.step` versus `track` dispatch, redundant `RotationBudgetEstimator` paths and obsolete schedule selection once the replacement passes. Do not expose a second follower or per-auto mode. Compare old and new binaries offline.

**Aim ownership.** Currently an override skips tracking while [Follower.java L1198–1220](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L1198-L1220) still supplies the old path headings to [VelocityProfiler.java L193–205](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/VelocityProfiler.java#L193-L205). Rebuild only the affected remaining reference and drop stale budgets on aim entry, change and release. Test identical live aim over two otherwise identical paths with very different abandoned headings. For active TB3 driving, route the scoring aim and its rate into that reference and verify exactly one yaw command reaches swerve. Preserve independent manual aiming, X-brake and safety ownership when TB3 does not own motion. Gate the ownership change on measured shooting readiness and tracking.

**Runtime budget.** Keep candidate search and nominal trace generation off the robot loop. Use a small fixed-size working set for online updates. Measure allocation, cold enable, warm runs, p95/p99 and worst observed loop durations on the controller. On worker delay, continue the last valid feasible reference with measured feedback and braking protection. Never execute a stale segment. When no valid plan exists, preserve the existing safe planning hold and report why.

### Change 5 — Make expected paths useful

| Display | Meaning and implementation |
|---|---|
| Authored path | Static geometry, points, tolerances, direction, target frame and finish. Preserve author intent even when timing changes. |
| Expected motion | Timestamped predicted achieved pose from the resolved reference and starting module state. Freeze the version at segment entry for honest comparisons. Clearly label assumed module angles before enable. |
| Live prediction | Optional remaining estimate from current measurements. Version changes after disturbance or new aim. Never overwrite the original forecast with measured samples. |
| Actual motion | Measured or simulated pose, yaw, speeds and modules. Overlay with expected motion at equal time and equal distance. Show which wheel or constraint actually limited progress. |

Replace the linear heading interpolation at [Follower.java L349–381](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/Follower.java#L349-L381) for the plotted trajectory. Sample the same reference used by the follower and keep the predicted response separately labeled. Use time samples for stationary turns. Refine sampling at corners and fast yaw changes for clip checks. Warn about predicted bumper contacts and actual keepout entries separately. Do not silently reroute or slow a path to make a warning disappear.

Extend PreviewSchema, PreviewRunner, PreviewSim, LiveStartPreview and the VS Code schema/view together. Preserve old fields or bump the schema with a clear mismatch message. Seed SwervePlant from explicit angle/speed arrays, a logged snapshot or a clearly labeled assumed start. Expose forward, sideways, tangent, X-lock and custom presets. Keep state continuous between segments. Include the timing and command-owner differences found in Change 1. Make stale module data and a missed plan visible without adding operator controls to normal driving.

### Change 6 — Eliminate hidden execution paths and failure modes

| Priority | Change and regression test |
|---|---|
| High, independent fix | [Trailblazer.java L349–375](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Trailblazer.java#L349-L375) retains a failed live plan. [AlignRoutine.java L37–48](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/auto_align/AlignRoutine.java#L37-L48) checks only readiness. Surface a terminal failure with one logged reason, stop safely, clear the trajectory owner on release, invalidate the failed request and allow the next press to retry. Verify no resubmission storm, stale command or endless PLANNING. Distinguish failure from a slow plan and mechanism waiting. |
| High | [TrailblazerAuto.java L75–85](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/autos/TrailblazerAuto.java#L75-L85) silently calls driveNow for undeclared paths. [AutoActions.java L107–126](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/autos/AutoActions.java#L107-L126) uses a generated score recovery segment beyond 0.3 m. Make live preparation explicit and asynchronous, retain the score tolerance and validate responsiveness. Reject accidentally omitted declared segments. Remove driveNow after all callers migrate. |
| High | [Trailblazer.java L435–445](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Trailblazer.java#L435-L445) calculates clips on the worker, then [Trailblazer.java L302–321](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Trailblazer.java#L302-L321) recomputes in logging. Reuse cached clips for the same geometry, heading and alliance. Compute changed prediction clips off-loop and reject late results by generation. Test cancellation, alliance switch and moving starts. Profile the 1–10 tick latency estimate against actual worker completion and first observation. Change it only if prediction error warrants it. |
| High | [AutoActions.java L76–87](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/autos/AutoActions.java#L76-L87) forces field X to ±4 m/s after limiting. Express the required crossing velocity in the planning inputs. Verify full-command feasibility, heading, bump traversal and shot timing before removing the override. If a physical crossing requires a separate robot action, explicitly log ownership and exclude it from TB3 prediction claims. |
| Medium | Compare first enabled direct versus interpolated behavior with identical initial commands. Preserve the faster safe response and model the actual publisher timeline. Share the common update, submission and logging code between auto and align without hiding robot-specific ownership decisions. |
| Medium | Isolate the hood demo supplier from general alignment. Name the 0.127 m wait offset. Show selected target, ready route, wait reason and release condition. Keep target lock while held. Test readiness changing during preparation and approach. Do not bypass a required mechanism stop merely because a prediction says it will be ready. |
| Low | Keep the single background executor. Rename isStaged to isInstalledAndUnstarted. [Launch removal](https://github.com/team581/offseason-2026/commit/28fa33f4f622c4601d34f00924689d6a59ee0897) stays intact. Audit direct constructors and external consumers of Target.Travel. If unused, delete the target and related preview, docs and math together. |

### Change 7 — Simplify authoring and the docs

Proposed API, with speed in m/s. Keep `relativeTo`, directed turns and explicit heading deadlines.

```java
Trailblazer.segment("trench-rotation")
    .point(END)
    .counterClockwise()
    .build();

Trailblazer.segment("hub")
    .relativeTo(HUB_FRONT_SHOT)
    .point(-1, 0)
    .point(0, 0, 180)
    .build();

Trailblazer.segment("handoff")
    .point(EXIT_POSE)
    .endSpeed(1.5)
    .build();
```

1. Use a neutral point verb. Intermediate points pass through. The final point stops by default. Preserve the existing strict trailing-through error during migration so an accidentally deleted endpoint cannot silently become a stop. Validate modifier placement and finite speed. A positive endSpeed requests a moving finish subject to limits. Display the requested and predicted crossing speeds.
2. A moving finish completes at crossing. Preserve the previous command, actual module state and yaw continuity into the next segment. Validate the next entry speed and braking distance before crossing. When no successor is ready, keep [PathBuilder.java L439–458](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/PathBuilder.java#L439-L458)'s braking extension and show its footprint. Distinguish finish crossing from settled completion in the UI and tests.
3. Convert face(degrees) calls to poses. Preserve angle and frame math, direction, gates and deadlines. Migrate robot routines, tests, source mapping, preview autofix and examples together. Remove the old verbs after checking consumers. Keep a single resolved endpoint for chaining and display.
4. Keep relativeTo as a rigid transform. Rotate local XY by target yaw, add target XY and add local yaw to frame yaw. Apply alliance transform once. Label local axes, final robot arrow and live-start approach frame separately. In CompAutoField, normalize 1800° to 0° only after an equivalent-pose test. Changing it to 180° would reverse the hub approach.
5. Update docs/writing-autos-tb3.md and planning/03 and 04 with real examples, one diagram of the worker and tick, heading semantics, inputs, finish and failure behavior. Fix the no-wait example or generalize AutoAlignTarget's WaitingAlign factory. Update testbed chooser names and 3 m right exit from AutoSelection and CompAutoField. Archive the completed alignment cleanup plan, move TeleopTB3DemoGoals.md out of production sources and identify right climb as unimplemented. Fix the SwervePlant angle comment and remove obsolete launch and runtime API references.

## 4 · Validation and release criteria

### Compare the same task under the same conditions

| Cases | What must hold |
|---|---|
| Post-trench, straight leave, both alignment targets, ready and wait routes, full autos on both alliances | Joint arrival on ordinary moving turns, correct frame, no unexpected wait or extra turn, valid stop or handoff. Compare identical inputs before comparing real routines with different starting conditions. |
| Forward, lateral, tangent, X-lock, mixed angles, nearly reversed axes, moving starts and moving handoffs | Keep achievable motion when already aligned. Predict reduced early response where measured. No deadlock at zero speed, direction flip chatter, startup pulse or extra waiting state. |
| Short large-angle moves, zero-distance turn, 0° change, wraparound, forced long turn, through heading tolerance, gate, early deadline | No division by zero, uncommanded full spin, extra stop diagnostics or missed marker. Preserve direction across alliance transforms. |
| Live aim entry, moving aim and release, score recovery, bump crossing, manual handback | One known drive owner, no stale budget, no yaw discontinuity or loss of scoring performance. |
| Push backward, localization jump, missed tick, delayed worker, canceled plan, stale module data and failed plan | No stale activation, unsafe command, replayed marker, blocked robot loop or permanent planning state. |
| Three drivetrain profiles, varied steer/drive lag, inertia, traction, battery state, noisy measurements and timing jitter | Separate calibration and validation data. Keep real limits. Report worst cases and distributions, including failures. |

### Proposed acceptance gates

- **Completion and synchronization.** Use the existing per-goal position, linear speed, angle and yaw-rate tolerances. Record the start of the final continuous in-tolerance interval for XY and yaw separately before shared dwell. For substantial ordinary stop turns target a difference of at most one nominal 20 ms tick in deterministic nominal simulation. Report time spent rotating after translation and distance traveled after yaw settles. Also inspect yaw versus progress so an early spin followed by a tiny correction cannot pass. Exclude zero-turn and explicit early deadlines.
- **Speed.** For matched feasible cases target no increase in total elapsed time. Retain the existing regression triggers in [compare_tb3.py L38–56](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/tools/compare_tb3.py#L38-L56), including 20 ms drive time, 5 mm cross-track or clearance degradation and 0.5° additional overshoot. Flag smaller repeatable losses too. Investigate every new slowdown against active module limits, planning delay and command submission. Never accept a slower run solely to improve prediction or synchronization. If an old estimate was physically impossible, compare measured completions and document the evidence.
- **Prediction.** Score the frozen prediction at 20, 50, 100 and 200 ms, across the full leg and at completion. Interpolate timestamps consistently. Measure XY error, wrapped heading error, yaw-rate error, time-to-finish error and maximum deviation. Require lower median and p95 early error on held-out misaligned starts beyond measurement noise, without material regression for aligned or moving starts. Also report signed bias to expose systematic optimism. Set hardware tolerances from repeatability before tuning.
- **Safety and correctness.** No new module violations, contact, heading misses, failed stops or dropped handoffs. Audit physical wheel state and submitted demand separately. The present speed-based steering audit cannot validate starts from rest. Review newly detected pre-existing contacts separately from changes to the driven trajectory.
- **Cost.** No new missed loop deadlines, waits for module data, planner-thread joins or unbounded allocation on the control loop. Check cold start, concurrent preview workload where applicable and worst-case long paths on target hardware. Retain the prior release if candidate timing is unacceptable.

### Execution and rollout

1. Run the following from the repository root after adding the failing cases and again after each behavior change. Add live-start align and initial module orientation cases to the comparison utility. Keep auto and align test packages in scope.

```sh
./gradlew :shared:test :comp-bot:test
python3 tools/compare_tb3.py
```

2. Check preview parsing, navigation, autofix, both alliance overlays, module presets and timing plots. Compare archived baseline to candidate without updating the baseline. For a regression, save the smallest reproducer, active constraint, reference and actual trace.
3. On carpet, use matched runs with natural or manually established initial wheel orientations, randomized order, repeated trials and recorded battery state. Begin with low-risk straight and turn tests in clear space. Compare real response against prediction before enabling timing changes. Validate post-trench, combined motion, both align routes, handoffs and finally full routines. Reserve independent runs for final scoring.
4. Review timing, clearance, driver handback, shot readiness and startup traces together. Roll back the offending change if it fails. Keep a known-good build for comparison, with no legacy follower selector shipped. Update baselines only after explaining each intentional delta.
5. **Pre-alignment is outside this plan.** Reconsider only with repeatable evidence of a net improvement from the same original state through the same valid finish, including all setup time, energy and lost opportunities to move. A faster first few milliseconds after starting with wheels already pointed proves no such benefit.

## Sources

- [TrailblazerTrenchRotationAuto.java L21–27](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/comp-bot/src/main/java/frc/robot/autos/TrailblazerTrenchRotationAuto.java#L21-L27) defines the reference motion. [HeadingSchedule.java L134–154](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/math/HeadingSchedule.java#L134-L154) supplies the original interpolation.
- [SwervePlant.java L186–232](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/preview/SwervePlant.java#L186-L232) supplies the isolated response experiment. [TrailblazerConfig.java L89–103](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/TrailblazerConfig.java#L89-L103) supplies 581 geometry and nominal lag.
- [PreviewSim.java L828–862](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/preview/PreviewSim.java#L828-L862) records the existing module and motion samples. [Trailblazer.java L302–321](https://github.com/team581/offseason-2026/blob/534bee6e1a7570dab2856a96ada72433c84c473b/shared/src/main/java/com/team581/trailblazer3/Trailblazer.java#L302-L321) publishes the logged path.
- See [the authoring guide](writing-autos-tb3.md) and [the previous alignment cleanup plan](trailblazer-align-cleanup-plan.md) for context on the API and documentation changes.
