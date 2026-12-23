# TB3 comp testbed

- Choose one of these on the auto chooser. The names come from `AutoSelection`:

  | Chooser name | What it drives |
  |---|---|
  | `Right Full Auto` | The full right-side auto, with intaking, bumps, and shooting |
  | `Right Trench Straight Line` | 3 m straight out of the right trench, without turning |
  | `Post Right Trench Line Rotation Test` | Continues from the end of the straight line, turning on the way |

- The straight line starts centered under the right trench, facing the alliance wall, and drives toward it.
- Output uses the dedicated Phoenix trajectory velocity request.
- Current defaults: 8.5 m/s² traction, 6.0 m/s² braking, 55 ms response lag.
- Clearance uses 35-inch square bumpers and a 4 cm margin.
- These defaults need carpet validation.
- So does the wheel prediction logged as `Trailblazer3/Prediction/*`. Nothing uses it to drive.

## Checks

- Run the commands in [Writing TB3 autos](writing-autos-tb3.md#compare-changes).
- Compare drive time, full preview output, and the bump/state machine tests before and after edits.
- Desktop plants do not establish hardware accuracy or controller timing.

## Calibration

- Measure lag, traction, and braking with the same drive request the autos use.
- Put measured values in `TrailblazerConfig`.
- For another robot, supply its mass, inertia, module locations, wheel radius, reductions, motors, and slip current.
