# Trailblazer 3 Auto Preview

Split-screen VS Code extension for previewing Team 581 Trailblazer 3 autonomous routines and path segments.

## Install

- Install `trailblazer-preview-0.5.0.vsix` with VS Code's **Extensions: Install from VSIX...** command, then reload the window.
- The first preview builds saved Java dependencies. Waypoint edits reuse the warm worker; helper changes trigger a rebuild.

## Robot model

- The bumper and extension bands are drawn from DogLog Studio's `doglog.jsonc` at the workspace root when it has the robot, and checked against the Java numbers: a difference over 1 mm shows a `ROBOT_DIMENSIONS_MISMATCH` warning. Trailblazer itself never reads the file.
- The swerve overlay (toolbar button) shows commanded and achieved module states and chassis velocity at the timeline cursor, after DogLog Studio's swerve widget.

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
