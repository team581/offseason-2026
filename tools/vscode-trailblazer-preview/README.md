# Trailblazer 3 Auto Preview

Split-screen VS Code extension for previewing Team 581 Trailblazer 3 autonomous routines and path segments.

## Install

- Install `trailblazer-preview-0.5.0.vsix` with VS Code's **Extensions: Install from VSIX...** command, then reload the window.
- The first preview builds saved Java dependencies. Waypoint edits reuse the warm worker; helper changes trigger a rebuild.

## Robot model

- The bumper and extension bands are drawn from DogLog Studio's `doglog.jsonc` at the workspace root when it has the robot, and checked against the Java numbers: a difference over 1 mm shows a `ROBOT_DIMENSIONS_MISMATCH` warning. Trailblazer itself never reads the file.
- The swerve overlay (toolbar button) shows commanded and achieved module states and chassis velocity at the timeline cursor, after DogLog Studio's swerve widget.

## Expected motion

- Turn on **Expected** to draw what the drivetrain should do next to the simulated robot, and **Live** for the prediction made 0.1 s ahead.
- Set **Wheels** to see what it costs when the wheels begin pointing the wrong way.
- What each number means: [Writing TB3 autos](../../docs/writing-autos-tb3.md#expected-motion).
