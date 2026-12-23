# Heading and rotation

- Implementation: `math/HeadingSchedule`, `HeadingController`, `CatchUpTurn`.
- Heading is independent of travel direction.
- `point(x, y, degrees)` and `point(pose)` give a heading. `point(x, y)` gives a position only.

## One plan

- Headings follow one smooth curve over distance along the path, through each point's heading.
- `reachHeadingBefore` moves where a heading is reached to before its point, in meters.
- `clockwise` and `counterClockwise` choose the turn direction; the default is shortest.
- Two headings at the same distance make the robot turn in place there.
- The curve is sampled at the furthest progress reached: pushed back, the robot holds the heading it had instead of unwinding.
- The turn is spread over the path as written, whatever is beside it. If a corner of the bumpers sweeps into an obstacle, the clip check reports a TURN clip and the author changes the path, for example with `reachHeadingBefore`.
- A turn uses up module speed and traction, so the speed profile slows where it needs to. See [speed and limits](02-velocity-profiler-and-limits.md).

## One controller

`HeadingController` does every turn: along a path, in place, and toward an aim.

- It tracks a reference heading. While the target moves smoothly, the reference is the target.
- When the target jumps, `CatchUpTurn` brings the reference to it as fast as the turn limits allow.
- The command is where the reference will be once the drive responds, plus heading P and yaw-rate D.
- It brakes in time to come to rest at the end of the turn.

## Aiming

- `Trailblazer.update(pose, speeds, headingOverride)`: while the override is set, the follower aims for it instead of the planned headings. Swerve owns the heading (on the comp bot, `Swerve.trajectoryHeadingOverride()` in the scoring and feeding states) and uses only Trailblazer's x/y speeds.
- The aim's turn takes its share of the module limits, so the robot slows enough to make it. How fast the aim moves is measured, so a moving aim is tracked too.
- Heading gates and through-point heading checks are skipped, and a stop's heading tolerance is checked against the aim.
- When the aim clears, the headings still ahead are spread over the rest of the path from where the robot faces. `Trailblazer3/PlannedPath` is drawn again.
- Logged as `Trailblazer3/HeadingOverride` (NaN when unset).

## Gates and completion

- By default the robot keeps driving while it turns.
- `waitForHeading` holds progress at the heading's distance until the robot faces it, or a timeout logs `HARD_GATE_BYPASSED`.
- Stop goals check heading error, angular speed, position, linear speed, and dwell.
- `HEADING_TOLERANCE_MISS` means the robot passed a point more than its tolerance away from the heading.

## Feedback

- Heading P and D live in `TrailblazerConfig.Carpet`.
- Verify both alliances, directed turns, clips, and missed-loop recovery after changes.
