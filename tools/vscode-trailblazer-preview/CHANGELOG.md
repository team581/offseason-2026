# Changelog

## Unreleased

- Drive from a moving start the way the robot does: it turns its velocity toward the first point right
  away, while the path is planned. The "Planning" option (hold zero or coast) is gone.

## 0.5.0

- Draw the expected motion next to the simulated robot, with how far off the robot is at the same
  time and the same distance.
- Optionally draw the live prediction, made 0.1 s ahead.
- Compare planned, expected and simulated time for each segment, and requested and simulated speed
  for a moving finish.
- Pick where the wheels point first: forward, sideways, ready to turn, X, or custom angles.
- Warn with `EXPECTED_CONTACT` when the path is clear but the robot is expected to touch something.
- Preview the plan the robot drives, and keep its speed between segments.

## 0.4.0

- Preview any file with static `List<AutoSegment>` sequences (such as an auto align target) from a
  live start, one chip per sequence; a cursor in a segment previews the first sequence that drives it.
- Rename the align timing slider to "Stops release" (`releaseMs`), with states Planning, To stop,
  Final and Done.

## 0.3.1

- Rebuild saved Java dependencies before starting the preview worker.
- Restart the worker after dependency changes, including `CompAutoField.fromRed` updates.
- Keep waypoint edits on the warm preview path; refresh the preview when a Java helper is saved.

## 0.3.0

- Initial release of Trailblazer 3 split-screen VS Code preview extension.
