# Writing TB3 autos

## A whole auto

```java
final class LeaveTrenchAuto extends TrailblazerAuto<LeaveTrenchAuto.State> {
  enum State {
    LEAVE,
    DONE
  }

  static final Pose2d START = CompAutoField.RIGHT_TRENCH_START;

  static final AutoSegment LEAVE =
      Trailblazer.segment("leave-trench").stopAt(CompAutoField.RIGHT_TRENCH_EXIT).build();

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
- Write everything on the Blue side. `CompAutoField.fromRed(x, y, degrees)` converts Red measurements.

## Points

Each point is a call, and the lines under it change that point.

```java
Trailblazer.segment("cycle-1")
    .through(fromRed(10.089, 7.0, -90))
    .within(0.25)
    .headingTolerance(15)
    .mark(Marker.START_INTAKE)
    .stopAt(SHOOT_POINT)
    .faceHub()
    .build();
```

| Point | |
|---|---|
| `through(pose)` / `through(x, y)` | Drive past it |
| `stopAt(pose)` / `stopAt(x, y, degrees)` | Stop there |
| `finishThrough(pose, speed)` | End the segment still moving, for the next segment |

| Change the last point | Default |
|---|---|
| `within(meters)` | Corner can be cut by 0.25 m |
| `headingTolerance(degrees)` | 2.5° |
| `face(degrees)`, `faceHub()` | A pose's heading |
| `reachHeadingBefore(meters)` | Reached at the point |
| `clockwise()`, `counterClockwise()` | Shortest turn |
| `waitForHeading()` | Doesn't stop to turn |
| `mark(Marker.NAME)` | No marker |

Segments drive at the robot's maximum. To slow one down, add `maxSpeed`, `maxAcceleration`,
`maxBraking`, `maxAngularSpeed` (deg/s), or `maxAngularAcceleration` (deg/s²) right after
`segment(...)`. The preview marks those segments `· limited` and lists the limits.

## Auto align targets

```java
HUB_FRONT(
    Trailblazer.segment("hub-front")
        .through(-1.0, 0.0)
        .within(0.1)
        .waitAt(-0.127, 0.0, 0.0)
        .stopAt(0.0, 0.0, 0.0)
        .alignAt(HUB_FRONT_SHOT)),
```

Points are written from the target: it is (0, 0) and +x is the way the robot faces when it arrives.
`waitAt` is where the robot waits for the mechanism; it is skipped if the mechanism is ready.

## Tuning

Everything tuned by hand is in `shared/src/main/java/com/team581/trailblazer3/TrailblazerConfig.java`:

- `Robot`: mass, inertia, wheels, gearing, module positions, motors. Change when the robot changes.
- `Carpet`: traction, braking, drive lag, heading P and D. Measure by driving on carpet.

Everything else (top speed, acceleration, turn limits) is calculated in `math/DrivetrainLimits`.

## Code map

- `Trailblazer` — the one object autos and auto align use: plans paths on a background thread, drives
  them, and logs `Trailblazer3/*`.
- `math/Follower` — the per-loop path following math.
- `Autos` — picks the auto, plans it while disabled, runs it, and sends speeds to swerve.
- `TrailblazerAuto` — the base class for autos.

## Compare changes

```sh
python3 tools/compare_tb3.py
./gradlew :shared:test :comp-bot:test --tests 'frc.robot.autos.*'
```

## On the robot

- `Autos/Step`: auto state. `Autos/AtExpectedStartPose`: within 0.25 m and 15° of the start.
- `Trailblazer3/Status`, `Diagnostic`, `LimitingFactor`: what the follower is doing and why it is slow.
- `Trailblazer3/CommandedSpeed` vs `MeasuredSpeed`: tracking.
- `Trailblazer3/PlannedPath` and `TargetPose`: the path and where on it the robot should be.
