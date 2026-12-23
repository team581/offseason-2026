# Simplify Trailblazer 3 auto align and remove launch and face aiming

> **Done, kept for history.** `through`, `stopAt`, and `face` below are now `point`. For how it works
> today, see [Writing TB3 autos](../writing-autos-tb3.md).

Write teleop auto align like a normal auto, with nothing specific to auto align in shared Trailblazer 3. Also remove launch aiming and face aiming. This plan covers offseason-2026 only. Porting it to reefscape-sprint comes later.

## What exists today

- **Align-specific code in shared Trailblazer 3:** `AlignPath`, `Builder.alignAt(...)`, `Builder.waitAt(...)`, `demo/ReefAlignDemo2025` with its test, and `preview/AlignPreview`. `AlignPreview` has its own copy of comp-bot's `AutoAlign` state machine.
- **Launch aiming has two parts:**
  - _Staged launch:_ while disabled, the wheels are pointed along the first path. This is `Trailblazer.launchCommand`, `Follower.previewLaunch`, `TrailblazerAuto.stagedLaunch`, `Autos.setStagedLaunch`, and Swerve's `STAGED` owner and `alignTrajectoryModules`.
  - _Launch wait:_ `Follower.launchAlignment` holds the path reference and sends a creep command until the measured wheels line up. Its input is `update(..., moduleAnglesRadians)`. This hold is what slows autos down.
- **Face aiming:** `HeadingPlan.Target.Point` and `faceHub()`, used on every `stopAt(SHOOT_POINT)` in `LeftTrenchAuto` and `RightTrenchAuto`.
- **How Trailblazer 2 let swerve own rotation:**
  - `DriveSource.getRequestedSpeeds(snapAngle)` passed swerve's angle to `getFieldRelativeSetpoint(..., trackerRotationOverride)`, so waypoint checks used swerve's heading.
  - Swerve then sent Trailblazer's x/y speeds with its own `FieldCentricFacingAngle`.
  - Comp-bot Swerve already does that second half in autonomous aiming states. Trailblazer 3 isn't told about it.

## Steps

Each step is one commit.

### 0. Record baselines

Extend `tools/compare_tb3.py` to run the align classes as well as `autos/`. Cover both targets, both alliances, and the mechanism ready at press, at 450 ms, and never. Save the results to `tools/tb3_baselines.json`.

### 1. Add a generic frame to the segment builder

This is the only addition to shared Trailblazer 3.

- Add `Trailblazer.segment(id).relativeTo(Pose2d target)`. Points after it are written from the target: the target is (0, 0) and +x is its heading.
- Apply it in `build()` with the existing `Goal.placedAt`, so the preview still maps each point to its source line.
- Store the frame on `AutoSegment` as nullable data, flipped by `forAlliance`. The preview uses it to place the start relative to the target.

Autos can use `relativeTo` too.

### 2. Write auto align like an auto

The paths and timing must not change.

- Move the planning and driving code out of `TrailblazerAuto` into a robot-side `TrailblazerRoutine<S>`: `drive`, `atGoal`, `passedMarker`, `stopDriving`, `timeout`, waiting for a plan, and handling a failed plan.
  - `TrailblazerAuto` extends it and plans ahead from the start pose, as today.
  - Align routines plan from the current pose and measured speed, then call `stop()` before `drive`, as `AutoAlign` does today.
- Each target becomes a class that declares its segments like an auto. The segment ids don't change, so logs and baselines still match:

  ```java
  final class HubFrontAlign extends WaitingAlign {
    static final AutoSegment DIRECT =
        Trailblazer.segment("auto-align-hub_front")
            .relativeTo(HUB_FRONT_SHOT)
            .through(-1.0, 0.0)
            .within(0.25)
            .stopAt(0.0, 0.0, 180.0)
            .build();
    static final AutoSegment TO_WAIT =
        Trailblazer.segment("auto-align-hub_front-to-wait")
            .relativeTo(HUB_FRONT_SHOT)
            .through(-1.0, 0.0)
            .within(0.25)
            .stopAt(-0.127, 0.0, 180.0)
            .build();
    static final AutoSegment FROM_WAIT =
        Trailblazer.segment("auto-align-hub_front-from-wait")
            .relativeTo(HUB_FRONT_SHOT)
            .stopAt(0.0, 0.0, 180.0)
            .build();
  }
  ```

- `WaitingAlign` is a robot-side routine on `AutoAlignState`. It follows the same steps as `AutoAlign` today:
  - `PLANNING` drives `DIRECT` if the mechanism is ready, otherwise `TO_WAIT`.
  - `WAITING` drives `FROM_WAIT` once the mechanism is ready and the robot is at the wait point.
  - `ALIGNING` becomes `ALIGNED` when the robot reaches the goal.
- `AutoAlign` runs the routine the way `Autos` runs the selected auto: it picks the closest `AutoAlignTarget`, creates its routine, calls `periodic()`, and sends the result to swerve. `RobotManager`, the `AutoAlign/*` logs, and the state names don't change.
- Delete from shared: `AlignPath`, `alignAt`, `waitAt` and `waitIndex`, and `ReefAlignDemo2025` with its test.
- Rename `AlignPreview` to a preview that can start anywhere, with nothing specific to auto align:
  - It runs the segment, `List<AutoSegment>`, or `Map<K, ...>` under the cursor from a chosen start pose and speed. Planning from a moving start works as it does now.
  - Rename "Mechanism ready" to "Stops release at (ms)". For the not-ready case, a target class declares `List.of(TO_WAIT, FROM_WAIT)`.
  - Bump the extension version and update its CHANGELOG.
- **Check:** `AutoAlignTest`, `AutoAlignPreviewTest` (now pointed at the `TO_WAIT` stop line), and the step 0 align cases match exactly.

### 3. Remove launch aiming

- **Shared:** remove `Ready.launch`, `launchCommand`, `previewLaunch`, `launchWait`, `launchAlignment`, the creep command, and both `update(..., moduleAnglesRadians)` overloads.
- **Robot:**
  - Remove `stagedLaunch`, `setStagedLaunch`, the `Trailblazer3/StagedLaunchFieldSpeeds` log, Swerve's `STAGED` owner, `alignTrajectoryModules`, `PointWheelsAt`, and `getModuleAnglesRadians`.
  - Remove the Swerve branches for having a trajectory command while disabled. They only existed for staging.
- **Keep:**
  - Planning from the measured pose when the robot is still and near the start pose. Rename `stageLaunch` to `planFromPose`.
  - Sending the first command directly (`FIRST_ENABLED`).
- **Don't change the model:** `steerRate`, the per-module steering limits in the velocity profiler and `VectorLimiter`, and steering in `SwervePlant`. Nothing uses measured wheel directions anymore.
- Remove the staged launch tests in `TrailblazerAutoTest`.
- **Expect:** autos get faster. Record the change for each auto.

### 4. Use fixed headings and let swerve override them

- Remove `Target.Point` and `faceHub()`, and the code for them in `Follower`, `HeadingSchedule`, `HeadingPlan`, `PreviewRunner`, and `TrailblazerTest`.
- Autos use a fixed heading: `.stopAt(SHOOT_POINT).face(SHOOT_HEADING)`. A helper in `CompAutoField` works out the rear-to-hub angle once. The heading at the stop is the same as today. The turn on the way in changes slightly.
- Add `Trailblazer.update(pose, speeds, @Nullable Rotation2d headingOverride)`. While the override is set:
  - The follower aims for it, so its speed limits leave room for the turn.
  - Heading gates and through-point heading misses are skipped.
  - The stop's heading tolerance is checked against the override.
  - `Trailblazer3/HeadingOverride` is logged.
- When the override clears, the follower starts again from the measured heading and goes back to the planned headings.
- Add `Swerve.trajectoryHeadingOverride()`. It returns the scoring or feeding angle in the aiming states, and null otherwise. `Autos` and `AutoAlign` pass it to Trailblazer. Swerve keeps its `fieldCentricSnaps` branch: Trailblazer's x/y speeds, with swerve's own heading control and feedforward.

### 5. Update docs and baselines

- Update `docs/writing-autos-tb3.md` (the align section and the `faceHub` row), `trailblazer3/planning/02` to `04`, and `TeleopTB3DemoGoals.md`.
- Accept the new baselines and list the change for each auto.

## Done when

- Shared Trailblazer 3 has no classes or builder methods specific to auto align.
- An align target is a class of segments written like an auto.
- Auto align gives the same results as the step 0 baselines.
- Nothing in Trailblazer or Swerve reads or aims the wheel directions.
- No segment aims at a point. In aiming states, swerve sets the heading and Trailblazer follows it.

## As implemented

- **Step 0:** the baselines were exact traces of the old code (align state, plans and commands every loop, and the preview output) instead of new `compare_tb3.py` cases. Steps 1 and 2 matched them exactly, apart from preview source line numbers.
- **Step 1:** `relativeTo` only places the points; `AutoSegment` stores no frame. The preview takes the approach frame from a sequence's first point to its final pose, as before.
- **Step 2:** the preview is `LiveStartPreview`. It runs the static `List<AutoSegment>` (or `Map` of them) under the cursor; the extension shows one chip per list. Each target class declares `READY` and `NOT_READY`.
- **Steps 3 and 4** are one commit, since both change the follower's update.
- **Step 3, measured in the preview against the old code:** LeftTrenchAuto 0.17 s faster, RightTrenchAuto 0.13 s, TrailblazerTrenchRotationAuto 0.05 s (undisturbed means). The kinematic test traces don't change, because they never passed wheel angles.
- **Step 4, measured against step 3:** a static stop heading joins the fixed headings before it in one heading-over-distance schedule, so the turn to the shooting heading now starts at the bump landing's heading anchor instead of after it. RightTrenchAuto is 0.38 s faster but misses the landing's 12° tolerance by about 1.4° on each cycle; LeftTrenchAuto is 0.54 s slower under its 210°/s turn cap. On the robot, the shot itself uses the separate score segment and swerve's aim.

## Open question

Starting wheel direction belongs in the model only. After step 3, compare expected and actual speeds at launch in the preview. Only if the gap matters, model the wheel turn in the planned velocity profile. Don't add it to the follower.
