# Measurements

Before and after numbers for this change. Fill the "After" tables from the same tool at the end of stage 1 and stage 2.

## Metrics

- Drive time: seconds of driving segments in the preview. Shooting waits are not included.
- Peak speed: highest achieved speed, m/s.
- Cross-track: worst distance from the planned line, m.
- Clearance: smallest distance to a keepout, m. Negative is inside one.
- Heading overshoot: worst angle past a segment's final heading after first reaching it, degrees.
- Tolerance misses: heading tolerance points passed outside tolerance.
- Errors: error diagnostics from the run.

Drive time counts as not slower when it is within one loop period (0.02 s) of the time before. Decided Dec 7.

## Before

Preview sim, commit `663c0060`, seed 581. Red and blue are identical.

| Auto | Robot | Drive time | Peak speed | Cross-track | Clearance | Heading overshoot | Tolerance misses | Errors |
|---|---|---:|---:|---:|---:|---:|---:|---|
| LeftTrenchAuto | Comp (581) | 21.88 | 3.57 | 0.029 | 0.025 | 8.1 | 1 |  |
| LeftTrenchAuto | Offseason (9991) | 21.88 | 3.50 | 0.028 | 0.025 | 8.2 | 1 |  |
| LeftTrenchAuto | New member (9981) | 22.16 | 3.67 | 0.031 | 0.025 | 8.1 | 1 |  |
| LeftTrenchLeaveAuto | Comp (581) | 2.68 | 3.61 | 0.000 | -0.575 | 0.0 | 0 | KEEPOUT_VIOLATION |
| LeftTrenchLeaveAuto | Offseason (9991) | 2.72 | 3.53 | 0.000 | -0.574 | 0.0 | 0 | KEEPOUT_VIOLATION |
| LeftTrenchLeaveAuto | New member (9981) | 2.68 | 3.74 | 0.000 | -0.578 | 0.0 | 0 | KEEPOUT_VIOLATION |
| RightTrenchAuto | Comp (581) | 17.92 | 3.59 | 0.028 | 0.025 | 4.3 | 6 |  |
| RightTrenchAuto | Offseason (9991) | 18.08 | 3.52 | 0.028 | 0.025 | 4.3 | 5 |  |
| RightTrenchAuto | New member (9981) | 18.38 | 3.66 | 0.031 | 0.025 | 4.4 | 7 |  |
| TrailblazerTrenchAuto | Comp (581) | 1.56 | 3.60 | 0.000 | 0.154 | 0.0 | 0 |  |
| TrailblazerTrenchAuto | Offseason (9991) | 1.56 | 3.53 | 0.000 | 0.154 | 0.0 | 0 |  |
| TrailblazerTrenchAuto | New member (9981) | 1.60 | 3.67 | 0.000 | 0.154 | 0.0 | 0 |  |
| TrailblazerTrenchRotationAuto | Comp (581) | 1.88 | 2.91 | 0.001 | 0.055 | 4.6 | 0 |  |
| TrailblazerTrenchRotationAuto | Offseason (9991) | 1.88 | 2.93 | 0.000 | 0.055 | 4.6 | 0 |  |
| TrailblazerTrenchRotationAuto | New member (9981) | 1.90 | 2.80 | 0.001 | 0.051 | 5.3 | 0 |  |

Things already wrong before this change:

- `LeftTrenchLeaveAuto` reports `KEEPOUT_VIOLATION` at 0.24 s on every robot. `tools/compare_tb3.py` stops on any error, so it cannot produce a baseline on this commit.
- `RightTrenchAuto` misses 5–7 heading tolerance points and `LeftTrenchAuto` misses 1.
- The rotation test overshoots its final heading by about 5°.

## Before, on the robot

Comp bot, Dec 1 rotation test (log `2026/2026-12-01/18-21-20`, enabled at 1004.70 s), next to the preview of the same auto:

| | Robot | Preview |
|---|---:|---:|
| Drive time | 2.29 s | 1.88 s |
| Heading reaches 180° | 1.28 s | 1.06 s |
| Heading overshoot, first | 8° | 5° |
| Heading overshoot, worst | 20° | 5° |
| Speed held during the turn | 1.99 m/s | 1.99 m/s |
| Loop period, median / worst | 32 ms / 100 ms | 20 ms / 20 ms |

## Not measured yet

- Headless CTRE simulation times (task 1.4).
- Loop time of the follower update.

Audit failures before are from the baseline commit with only the audit added (`ModuleAudit` and a `steerRate()` that changes nothing else), so both sides are checked against the same steering limit.

## After stage 1

Preview sim, Dec 7 working tree, seed 581, `tools/compare_tb3.py --ref 663c0060 --no-disturbances`. Blue shown. Peak speed was not recorded for this run.

| Auto | Robot | Drive time | Cross-track | Clearance | Heading overshoot | Tolerance misses | Audit failures |
|---|---|---:|---:|---:|---:|---:|---:|
| LeftTrenchAuto | Comp (581) | 20.50 (-1.38) | 0.030 | 0.025 | 0.0 | 1 | 0 |
| LeftTrenchAuto | Offseason (9991) | 20.56 (-1.32) | 0.030 | 0.025 | 0.0 | 1 | 0 |
| LeftTrenchAuto | New member (9981) | 20.82 (-1.34) | 0.033 | 0.025 | 0.0 | 1 | 0 |
| LeftTrenchLeaveAuto | all | unchanged | unchanged | unchanged | unchanged | unchanged | 0 |
| RightTrenchAuto | Comp (581) | 17.50 (-0.42) | 0.021 | 0.025 | 1.6 | 6 | 0 |
| RightTrenchAuto | Offseason (9991) | 17.80 (-0.28) | 0.023 | 0.025 | 1.6 | 5 | 0 |
| RightTrenchAuto | New member (9981) | 17.96 (-0.42) | 0.024 | 0.025 | 1.6 | 7 | 0 |
| TrailblazerTrenchAuto | all | unchanged | unchanged | unchanged | unchanged | unchanged | 0 |
| TrailblazerTrenchRotationAuto | Comp (581) | 1.90 (+0.02) | 0.000 | 0.092 | 0.0 | 0 | 0 |
| TrailblazerTrenchRotationAuto | Offseason (9991) | 1.90 (+0.02) | 0.000 | 0.092 | 0.0 | 0 | 0 |
| TrailblazerTrenchRotationAuto | New member (9981) | 1.90 (+0.00) | 0.000 | 0.092 | 0.0 | 0 | 0 |

Disturbance suite at stage 1 (216 runs): 8 runs worse than before.

- `TrailblazerTrenchRotationAuto` spin, 581 and 9991, both alliances: drive time +0.04 to +0.06 s. While spinning at about 4.5 rad/s the robot now holds 1.75 m/s instead of 1.99 m/s, because 1.99 m/s at that turn rate exceeds the wheel speed limit (the 17–19 audit failures before).
- `RightTrenchAuto` push-along, 581: cross-track 0.145 → 0.153 m.
- `TrailblazerTrenchAuto` vision heading jump, 9991: clearance 0.117 → 0.109 m.

## After stage 2

Stage 2 was tried in two steps. Every fixed heading became a heading over progress (task 6.1); this was kept. Deleting `RotationBudgetEstimator`, `rotationSpeed`, and `rotationAccel` (task 6.2) was reverted: with time-based turns no longer reserved in the profile, `RightTrenchAuto` took about 1 s longer with 0.20–0.26 m cross-track, `LeftTrenchAuto` missed 3–6 more heading tolerance points, and three `TrailblazerTest` cases failed. The remaining time-based headings (face travel, face a point, and turns in place) still need the estimate.

Preview sim, Dec 7 working tree, seed 581, `tools/compare_tb3.py --ref 663c0060`. Blue shown; Red matches except `RightTrenchAuto` on 581 (17.64 s). Each cell is the value after, then the change.

| Auto | Robot | Drive time | Peak speed | Cross-track | Clearance | Heading overshoot | Tolerance misses | Errors | Audit failures |
|---|---|---:|---:|---:|---:|---:|---:|---|---:|
| LeftTrenchAuto | Comp (581) | 20.50 (-1.38) | 3.57 (-0.00) | 0.030 (+0.002) | 0.025 (+0.000) | 0.0 (-8.1) | 1 (+0) |  | 0 (was 121) |
| LeftTrenchAuto | Offseason (9991) | 20.56 (-1.32) | 3.50 (-0.00) | 0.030 (+0.002) | 0.025 (+0.000) | 0.0 (-8.2) | 1 (+0) |  | 0 (was 107) |
| LeftTrenchAuto | New member (9981) | 20.82 (-1.34) | 3.67 (-0.01) | 0.033 (+0.002) | 0.025 (+0.000) | 0.0 (-8.1) | 1 (+0) |  | 0 (was 116) |
| LeftTrenchLeaveAuto | Comp (581) | 2.68 (+0.00) | 3.61 (+0.00) | 0.000 (+0.000) | -0.575 (+0.000) | 0.0 (+0.0) | 0 (+0) | KEEPOUT_VIOLATION | 0 (was 0) |
| LeftTrenchLeaveAuto | Offseason (9991) | 2.72 (+0.00) | 3.53 (+0.00) | 0.000 (+0.000) | -0.574 (+0.000) | 0.0 (+0.0) | 0 (+0) | KEEPOUT_VIOLATION | 0 (was 0) |
| LeftTrenchLeaveAuto | New member (9981) | 2.68 (+0.00) | 3.74 (+0.00) | 0.000 (+0.000) | -0.578 (+0.000) | 0.0 (+0.0) | 0 (+0) | KEEPOUT_VIOLATION | 0 (was 0) |
| RightTrenchAuto | Comp (581) | 17.50 (-0.42) | 3.59 (+0.00) | 0.021 (-0.007) | 0.025 (+0.000) | 1.6 (-2.7) | 6 (+0) |  | 0 (was 151) |
| RightTrenchAuto | Offseason (9991) | 17.80 (-0.28) | 3.52 (+0.00) | 0.023 (-0.005) | 0.025 (+0.000) | 1.6 (-2.7) | 5 (+0) |  | 0 (was 129) |
| RightTrenchAuto | New member (9981) | 17.96 (-0.42) | 3.66 (+0.00) | 0.024 (-0.007) | 0.025 (+0.000) | 1.6 (-2.8) | 7 (+0) |  | 0 (was 140) |
| TrailblazerTrenchAuto | Comp (581) | 1.56 (+0.00) | 3.60 (+0.00) | 0.000 (+0.000) | 0.154 (+0.000) | 0.0 (+0.0) | 0 (+0) |  | 0 (was 0) |
| TrailblazerTrenchAuto | Offseason (9991) | 1.56 (+0.00) | 3.53 (+0.00) | 0.000 (+0.000) | 0.154 (+0.000) | 0.0 (+0.0) | 0 (+0) |  | 0 (was 0) |
| TrailblazerTrenchAuto | New member (9981) | 1.60 (+0.00) | 3.67 (+0.00) | 0.000 (+0.000) | 0.154 (+0.000) | 0.0 (+0.0) | 0 (+0) |  | 0 (was 0) |
| TrailblazerTrenchRotationAuto | Comp (581) | 1.82 (-0.06) | 2.41 (-0.51) | 0.000 (-0.000) | 0.059 (+0.004) | 0.0 (-4.6) | 0 (+0) |  | 0 (was 19) |
| TrailblazerTrenchRotationAuto | Offseason (9991) | 1.84 (-0.04) | 2.41 (-0.53) | 0.000 (+0.000) | 0.059 (+0.005) | 0.0 (-4.6) | 0 (+0) |  | 0 (was 17) |
| TrailblazerTrenchRotationAuto | New member (9981) | 1.84 (-0.06) | 2.44 (-0.36) | 0.000 (-0.001) | 0.058 (+0.008) | 0.0 (-5.3) | 0 (+0) |  | 0 (was 18) |

Disturbance suite (216 runs): 4 runs worse than before, 108 at least one loop faster.

- `RightTrenchAuto` push-along, 581, both alliances: cross-track 0.145 → 0.153 m.
- `TrailblazerTrenchAuto` vision heading jump, 9991, both alliances: clearance 0.117 → 0.109 m. A 10° heading jump at 3.5 m/s: translation keeps every module's wheel speed, so heading correction has none left until the robot slows; before, translation gave some up.

The rotation auto spin regression from stage 1 is gone (1.84 s, was 1.88–1.90 s).

Line count of `trailblazer3/math`: 3202 before, 3564 after (+362). The acceptance item that it does not grow is not met; the removal stage 2 planned was the part reverted.
