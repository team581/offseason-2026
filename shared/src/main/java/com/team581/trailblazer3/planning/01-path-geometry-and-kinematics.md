# Geometry and progress

- Implementation: `math/PathBuilder`. Obstacles are checked afterwards by `field/PathClipCheck`; they never change the path.
- A segment ends at a stop or a moving finish. Intermediate goals pass through.
- The path starts where the robot will be driving at the first goal (see [Starting while moving](02-velocity-profiler-and-limits.md#starting-while-moving)) and joins goals with lines and circular fillets.
- A through goal's `withinMeters` bounds corner rounding.
- Adjacent fillets share available straight-line distance.
- Exact reversals without a stop are rejected.
- The clip check sweeps the rotated bumper rectangle along the planned poses (at most 2.5 cm and 5° apart) against the hard keepouts and the field wall, and reports each overlap as a clip. See [developer tooling](05-developer-tooling.md#obstacle-clips).
- A moving finish (`endSpeed`) extends the path in a straight line, for handoff or braking. The clip check includes it.
- The segment finishes when the robot crosses its last point, before any of that extra line.

## Progress

- Project measured position onto nearby path pieces.
- Restrict projection to the local goal window to avoid jumping across route crossings.
- Advance high-water progress up to any closed heading gate.
- Record each through marker when progress passes its anchor.

## Examples

- Wider corner tolerance: more room for a fillet, subject to neighbors. If the wider fillet runs into an obstacle, the preview shows a clip; the path is not shrunk to avoid it.
- Robot starts off the tape mark: it leaves from where it is, and a new path is planned from there.
- Robot is pushed off the route: unified cross-track feedback steers back onto the fixed path.
