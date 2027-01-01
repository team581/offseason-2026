# Writing autos

## A whole auto

```java
final class LeaveTrenchAuto extends TrailblazerAuto<LeaveTrenchAuto.State> {
  enum State {
    LEAVE,
    DONE
  }

  static final Pose2d START = CompAutoField.RIGHT_TRENCH_START;

  static final AutoSegment LEAVE =
      Trailblazer.segment("leave-trench").point(CompAutoField.RIGHT_TRENCH_EXIT).build();

  LeaveTrenchAuto(RobotManager robot, Trailblazer trailblazer) {
    super(State.LEAVE, START, robot, trailblazer, LEAVE);
  }

  @Override
  protected void afterTransition(State newState) {
    switch (newState) {
      case LEAVE -> drive(LEAVE);
      case DONE -> stopDriving();
    }
  }

  @Override
  protected State getNextState(State state) {
    return state == State.LEAVE && atGoal() ? State.DONE : state;
  }
}
```

Add it to the chooser with one line in `AutoSelection`: `LEAVE_TRENCH("Leave Trench", LeaveTrenchAuto::new)`.

- Pass every segment the auto drives to `super(...)`, in order. They are planned while disabled.
- `drive`, `atGoal`, `passedMarker`, `stopDriving`, `timeout`, and `prepareNext` are the auto's tools.
- `driveLive(segment)` drives a segment that wasn't planned ahead, such as going back to a spot the
  robot was pushed off. Call it every loop. The robot starts back right away, and the auto
  keeps running. Don't pass these segments to `super(...)`.
- Write everything on the Blue side. `CompAutoField.fromRed(x, y, degrees)` converts Red measurements.

## Points

Each `point` is a place to drive to, and the lines under it change that point. The robot **drives
through every point but the last, where it stops**.

```java
Trailblazer.segment("cycle-1")
    .point(fromRed(10.089, 7.0, -90))
    .within(0.25)
    .headingTolerance(15)
    .mark(Marker.START_INTAKE)
    .point(SHOOT_POSE)
    .build();
```

| Point | |
|---|---|
| `point(x, y)` | Go here. The robot keeps turning toward the next heading |
| `point(x, y, degrees)` / `point(pose)` | Go here, facing this way |

| Change the point above | Default |
|---|---|
| `within(meters)` | Corner can be cut by 0.25 m. Not on the last point |
| `headingTolerance(degrees)` | 2.5°. Not on a stop |
| `reachHeadingBefore(meters)` | Reached at the point |
| `clockwise()`, `counterClockwise()` | Shortest turn |
| `waitForHeading()` | Doesn't stop to turn |
| `mark(Marker.NAME)` | No marker |
| `endSpeed(metersPerSecond)` | Stops. Only on the last point |

- The last point needs a heading, unless it has an `endSpeed`.
- To turn on the way, write only where the turn ends:
  `segment("trench-rotation").point(END).counterClockwise()`.
- `build()` throws if a line doesn't fit its point, such as `within` on the last one.

### Ending without stopping

`endSpeed(1.5)` finishes the segment as the robot crosses the last point, at up to 1.5 m/s. Start the
next segment right then: it goes on from the speed the robot already has.

- The limits can make it slower. The preview lists the speed you asked for, the one expected, and the
  one the simulated robot reached.
- If nothing starts next, the robot brakes in a straight line past the point. The clip check includes
  that braking.

Segments drive at the robot's maximum. To slow one down, add `maxSpeed`, `maxAcceleration`,
`maxBraking`, `maxAngularSpeed` (deg/s), or `maxAngularAcceleration` (deg/s²) right after
`segment(...)`. The preview marks those segments `· limited` and lists the limits.

## Auto align targets

An auto align target is written like an auto: segments in a class, driven by a state machine. Write
its points from the target with `relativeTo`: the target is (0, 0), +x is the way the target faces, and
headings are relative to it. A heading of 180 ends facing the opposite way from the target.

```java
final class HubFrontAlign extends WaitingAlign {
  static final AutoSegment DIRECT =
      Trailblazer.segment("auto-align-hub_front")
          .relativeTo(HUB_FRONT_SHOT)
          .point(-1.0, 0.0)
          .within(0.25)
          .point(0.0, 0.0, 180.0)
          .build();
  // TO_WAIT stops at the wait point, FROM_WAIT drives on to the target.

  static final List<AutoSegment> READY = ImmutableList.of(DIRECT);
  static final List<AutoSegment> NOT_READY = ImmutableList.of(TO_WAIT, FROM_WAIT);
}
```

`WaitingAlign` drives `READY` when the mechanism is ready, and otherwise drives to the wait point and
on once it is. Add the target to `AutoAlignTarget`. The preview runs each static `List<AutoSegment>`
from where align is pressed; "Stops release" sets when the robot may leave its intermediate stops.

A target that never waits for a mechanism still extends `WaitingAlign`. Always say it's ready:

```java
NoWaitAlign(RobotManager robot, Trailblazer trailblazer, BooleanSupplier mechanismReady) {
  super(robot, trailblazer, () -> true, ROUTE, ROUTE);
}
```

A target that needs other steps extends `AlignRoutine<AutoAlignState>`. Its `getNextState` calls
`failure()` and goes to `FAILED` when there is one.

There are two targets: the front of the Hub and the right trench. The right climb tower is **not
implemented**.

## Tuning

Everything tuned by hand is in `shared/src/main/java/com/team581/trailblazer3/TrailblazerConfig.java`:

- `Robot`: mass, inertia, wheels, gearing, module positions, motors. Change when the robot changes.
- `Carpet`: traction, braking, drive lag, heading P and D. Measure by driving on carpet.

Everything else (top speed, acceleration, turn limits) is calculated in `math/DrivetrainLimits`, for each
swerve module: its wheel speed, traction, motor force, and steering rate. A turn while driving fits only
what each module has left, so a fast turn at speed slows the robot instead of slipping a wheel.

Headings are planned over the path, so the robot already slows where a turn needs it. The planner tries
a few ways of spreading each turn and keeps the fastest.

Segments only use static headings. To aim at something while driving, swerve overrides the heading: in
the scoring and feeding states `Swerve.trajectoryHeadingOverride()` returns the aim, and `Autos` and
`AutoAlign` pass it to `Trailblazer.update`. Trailblazer then drives toward that heading and its stop waits
for it; when the override clears, the headings still ahead are planned again from where the robot faces. Compute a shooting heading once, like
`CompAutoField.rearToHubDegrees(SHOOT_POINT)`.

## Obstacles

Trailblazer drives the path you write. It never bends a path, shrinks a corner, or delays a turn to
miss the hub, the climb tower, the trench barriers or the wall, and it doesn't move the path when the
robot is pushed or vision jumps. Instead every path is checked against the obstacles, and anything that would
hit one is reported as a clip:

- **Preview**: a red dot where the bumpers first touch, and the path in red while they overlap. Hover
  for what it hits ("Turn clips blue climb tower"); click to zoom to that pose and jump to the line.
  `Fix…` offers up to three edits, each checked by running the edited auto, with the time each one
  costs. Nothing is written until you click `Apply`, and Undo is right there.
- **Problems panel**: one warning per planned clip, on the line of the point after it.
- **Robot**: a fault per clip on the selected auto, such as
  `Path trench-rotation hits blue climb tower at (1.63, 2.87)`, cleared when you pick another auto.
- **Tests**: `AutoClipsTest` fails `:comp-bot:test` if any auto clips, on either alliance, for any
  robot.

A **turn clip** goes away if the turn finishes sooner or later: try `.reachHeadingBefore(meters)`, a
new `point(x, y, degrees)` before the obstacle, or turning the other way. A **path clip** needs
the path moved: add a point that goes around, or tighten a corner with `.within(meters)`. A hollow red
dot means the planned path is clear but the simulated robot touches the obstacle while following it or
after a disturbance.

## When something fails

| What happens | What the robot does |
|---|---|
| An auto's next plan isn't ready | Holds still, and logs `Trailblazer3/WaitingForPath` |
| An auto's path can't be planned | Idles for the rest of auto, and logs `Trailblazer3/PathPreparationFailure` |
| A `driveLive` path can't be planned | Holds still while the auto goes on. Give that state a `timeout` |
| An align path can't be planned | Goes to `FAILED` and holds still. Release the button and press it again |
| The pose or speed isn't a number | Commands zero until it is |
| The robot is pushed | Drives back to the same path |

## More

- [Expected motion in the preview](../../tools/vscode-trailblazer-preview/README.md#expected-motion)
- [Compare changes and simulate the full comp bot](../../shared/src/main/java/com/team581/trailblazer3/planning/06-verification-simulation-and-ci.md#compare-changes)
- [What the robot logs](../../shared/src/main/java/com/team581/trailblazer3/planning/04-runtime-integration-and-teleop-assist.md#logs)
- [How Trailblazer works](../../shared/src/main/java/com/team581/trailblazer3/planning/README.md)
