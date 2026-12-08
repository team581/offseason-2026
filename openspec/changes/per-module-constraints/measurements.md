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

- Disturbance suite (task 1.2).
- Per-module audit failures per run (task 2.2).
- Headless CTRE simulation times (task 1.4).
- Loop time of the follower update.

## After stage 1

To fill (task 5.1): same table, plus the change in each metric.

## After stage 2

To fill (task 6.3).
