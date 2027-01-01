# Verification

```sh
./gradlew :shared:test :comp-bot:test --tests 'frc.robot.autos.*'
python3 tools/compare_tb3.py --output /tmp/tb3-times.json
```

## Compare changes

```sh
python3 tools/compare_tb3.py
./gradlew :shared:test :comp-bot:test --tests 'frc.robot.autos.*'
```

`compare_tb3.py` runs every auto in the preview on both alliances and checks each case against its
baseline in `tools/tb3_baselines.json`. It exits 1 if any case got worse or its preview failed.

A case is `<Auto>:<Alliance>:<Robot>:<Profile>:<Disturbance>`, ex. `RightTrenchAuto:Red:581:lag95-mismatch:none`.

- **Robots:** 581, 9991, and 9981.
- **Profiles:** `default` is the robot's own `TrailblazerConfig`. The variants in
  `tools/tb3_profiles.json` change its mass, turning inertia, motors, wheel size, gear ratios, or
  response lag. `<name>` means Trailblazer expects the variant too. `<name>-mismatch` means the
  simulated robot moves like the variant while Trailblazer still expects the robot's own profile.
  Variants run on 581 only.
- **Disturbances:** pushes, a spin, and vision jumps, on the `default` profile only.

The report lists each case's inputs, drive time, peak path error, heading misses, and minimum clearance,
with the change from its baseline. Flagged cases print the command that repeats them.

```sh
python3 tools/compare_tb3.py --case RightTrenchAuto:Red:581:lag95-mismatch   # repeat one case
python3 tools/compare_tb3.py --profile default --no-disturbances             # quicker
python3 tools/compare_tb3.py --update-baseline                                # accept the new numbers
```

- To test another drivetrain, add a variant to `tools/tb3_profiles.json`. Its names are the
  `TrailblazerConfig` numbers, and unknown names are rejected. No Java changes are needed.
- Run `--update-baseline` when a change is meant to move the numbers, and commit the baseline with it.
- The preview's `simProfile` and `expectedProfile` request fields do the same for one preview.

### Full comp bot simulation

```sh
for alliance in blue red; do
  SIM_SCENARIO="auto:Post Right Trench Line Rotation Test" SIM_ALLIANCE=$alliance \
    ./gradlew :comp-bot:test --tests frc.robot.SimHarnessTest --rerun || break
done
```

`SimHarnessTest` runs the real comp bot code headless with the Phoenix simulation, in real time. While
the robot is disabled, it selects the auto on the dashboard chooser and checks that the robot reports
that auto and its start pose. Then it enables autonomous until `Trailblazer3/Status` reaches `AT_GOAL`
and `Autos/Step` reaches `DONE`, and disables.

- It fails on the wrong auto, the wrong start pose, a timeout, or `Trailblazer3/KeepoutViolation`.
- `SIM_AUTO_SECONDS` sets the timeout (default 15).
- `SIM_EXPECT_STEP` waits for another step instead of `DONE` and `AT_GOAL`, for an auto that ends by
  shooting. For `Right Full Auto`, use `SIM_AUTO_SECONDS=25 SIM_EXPECT_STEP=SHOOT_3`.
- `comp-bot/build/sim-summary.txt` lists what happened and the WPILOG's path in `comp-bot/logs/`.
- `--rerun` is needed because Gradle doesn't notice the environment variables change.
- It runs inside the test, so it doesn't conflict with another simulation or a dashboard.

## Existing regression coverage

- Rounded corners, adjacent fillets, keepouts, and exact reversals.
- Fixed headings, directed turns, hard gates, heading passage tolerances, and Hub aiming.
- Stops, moving finishes, markers, closed-loop routes, and cancellation.
- Offset starts, localization resets, nonfinite input, and missed ticks.
- Ideal and lagged plants.
- Preview compilation, source spans, cursor selection, schema parity, and both alliances.
- Auto transitions, timeouts, and bump tracker progression.

## Comparing a cleanup

- Require zero drive-time delta and matching preview output for each affected auto/alliance.
- Source locations and build timings may differ; trajectories and events must match.
- Run state machine and bump tests because previews simulate driving segments only.
- Keep regression tests that protect current behavior. Remove unused development wrappers and harnesses.

## Limits

- Preview durations omit shooting waits and bump sensor timing.
- Deterministic desktop parity checks a refactor; it does not measure carpet performance.
- Hardware timing, calibration, and target-controller allocation need separate measurement.
