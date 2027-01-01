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

## Expected motion

The preview's **Expected motion** panel shows what the drivetrain should do before anything goes wrong.
Turn its layers on and off to compare three things:

- **Expected**: the whole segment, calculated once when it starts.
- **Live**: a prediction 0.1 s ahead, made again every loop from how the wheels point.
- The simulated robot, including any push or vision jump you added.

Each segment lists the planned, expected, and simulated time. The panel also shows how far the robot is
from Expected at the same time, and at the same distance along the path. If only the first is large,
the robot is on the path but late.

- **Wheels** sets where the wheels point first: forward, sideways, ready to turn, in an X, or
  custom angles. Wheels pointing the wrong way cost time at the start.
- `EXPECTED_CONTACT` means the path is clear, but the robot is expected to swing into something.
- The preview's drivetrain assumes the same lag and no wheel slip, so matching it doesn't show that the
  real robot will. Check `Trailblazer3/Prediction/*` on carpet for that.

## Code map

- `Trailblazer` — the one object autos and auto align use: plans paths on a background thread, drives
  them, and logs `Trailblazer3/*`.
- `math/Follower` — the per-loop path following math.
- `math/JointReference` — when the robot plans to be where, and facing which way.
- `math/HeadingController` — turns the robot, for planned headings and for an aim.
- `math/ModuleResponse` — predicts motion from where the wheels point. It never drives the robot.
- `Autos` — picks the auto, plans it while disabled, runs it, and sends speeds to swerve.
- `TrailblazerAuto` — the base class for autos.
- `TrajectoryDriver` — sends Trailblazer's speeds to swerve, for autos and auto align.
- [How it fits together](../shared/src/main/java/com/team581/trailblazer3/planning/README.md) has a
  diagram.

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

## On the robot

- `Autos/Step`: auto state. `Autos/AtExpectedStartPose`: within 0.25 m and 15° of the start.
- `Trailblazer3/Status`, `Diagnostic`, `LimitingFactor`: what the follower is doing and why it is slow.
  `MODULE_SPEED` and `MOTOR_ACCELERATION` mean a single module is at its limit.
- `Trailblazer3/CommandedSpeed` vs `MeasuredSpeed`: tracking.
- `Trailblazer3/PlannedPath` and `TargetPose`: the path and where on it the robot should be.
  `PlannedSpeeds` has the speed planned at each of the path's poses when it's driven from rest, and `PlannedTopSpeed` the
  most the robot may go on it, both in m/s. The Path extension for Studio draws all of it on a field: it's in [dog-park-sandbox](https://github.com/team581/dog-park-sandbox/tree/main/tools/studio-path).
- `Trailblazer3/Timing/*`: seconds from asking for a segment to its plan being ready, first command,
  first movement, reaching the finish, settling, and finishing. `Timing/Segment` is its name.
  `FINISH_REACHED` is crossing the last point; `COMPLETED` is after settling there.
- `Trailblazer3/RequestedFieldSpeeds`: what Trailblazer asked for. `CommandFieldSpeeds`: what was sent.
  They differ while crossing a bump, which sets the speed across the field itself.
- `Swerve/TrajectoryOwner`: who chose those speeds: `INTERPOLATED`, `DIRECT`, `FIRST_ENABLED`, `BUMP`, or
  `NONE`. `Swerve/AppliedRequest` is what swerve ran; `AIM` means swerve turned the robot itself.
- `Trailblazer3/Prediction/*`: where the robot was expected to be 0.1 s ago, and how wrong that was.
  `Position/HeadingError` use the wheels and `ChassisPosition/HeadingError` don't. Nothing drives from
  these. `Source` is `CHASSIS` when the wheels weren't measured. Ignore it while crossing a bump.
- `AutoAlign/Route`, `WaitingFor`, `Failure`: the segment being driven, what align is waiting for, and
  why it gave up.
- `Trailblazer3/Clips`: what the current planned path hits, if anything, such as
  `blue climb tower at (1.63, 2.87), 9 cm deep` (field coordinates for the alliance being driven).
  `Trailblazer3/KeepoutViolation`: the measured pose is inside an obstacle while driving.

### When something fails

| What happens | What the robot does |
|---|---|
| An auto's next plan isn't ready | Holds still, and logs `Trailblazer3/WaitingForPath` |
| An auto's path can't be planned | Idles for the rest of auto, and logs `Trailblazer3/PathPreparationFailure` |
| A `driveLive` path can't be planned | Holds still while the auto goes on. Give that state a `timeout` |
| An align path can't be planned | Goes to `FAILED` and holds still. Release the button and press it again |
| The pose or speed isn't a number | Commands zero until it is |
| The robot is pushed | Drives back to the same path |
