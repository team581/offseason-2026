# Trailblazer 3

- [Write and test autos](../../../../../../../../docs/writing-autos-tb3.md).
- [Run the comp testbed](../../../../../../../../docs/trailblazer-3-testbed.md).
- `Trailblazer`: the one object robot code uses. Plans on a background thread and drives plans.
- `AutoSegment`, `Goal`, `HeadingPlan`: what an auto wrote. `TrailblazerConfig`: tuning values.
- `math`: geometry, heading, speed profile, command limits, and the per-loop `Follower`.
- `field/Field2026`: field dimensions and keepouts used by robot and preview.
- `preview`: the desktop runner and VS Code worker.

```mermaid
flowchart TB
    subgraph worker [Background thread, once per segment]
        Auto[Segment and start pose] --> Path[Build path]
        Path --> Headings[Spread headings over it]
        Headings --> Time[Time a few versions, keep the fastest]
        Time --> Clips[Check for clips]
    end
    subgraph loop [Robot loop, every 20 ms]
        Pose[Measured pose and speed] --> Progress[Find progress]
        Progress --> Turn[Turn toward the heading or aim]
        Turn --> Speed[Profile speed ahead]
        Speed --> Limits[Limit each module]
        Limits --> Owner[Bump crossing can replace part]
        Owner --> Drive[Swerve]
    end
    Clips -- finished plan --> Progress
    Pose -.-> Predict[Predict motion, logs only]
```

The loop never waits for the background thread. Until a plan is finished, the robot already drives toward the first point.

## Behavior

- Paths use straight lines and circular corner blends.
- Speed planning accounts for acceleration, braking, curvature, and rotation.
- Headings are fixed angles at points. Swerve can aim the robot instead while it shoots or feeds.
- Markers record passed waypoints. Stops require settling; moving finishes allow handoff.
- The runtime recovers onto the fixed segment geometry via unified cross-track and velocity control.
- Autos own mechanism and bump crossing state machines. Crossing a bump sets the speed across the field to 4 m/s itself, which is outside what Trailblazer plans or predicts.

## Notes

- [Geometry](01-path-geometry-and-kinematics.md)
- [Speed and limits](02-velocity-profiler-and-limits.md)
- [Heading](03-heading-and-rotation.md)
- [Runtime](04-runtime-integration-and-teleop-assist.md)
- [Tooling](05-developer-tooling.md)
- [Verification](06-verification-simulation-and-ci.md)
- [Calibration](07-empirical-calibration-routine.md)
- [Integration status](08-implementation-roadmap-and-migration.md)
