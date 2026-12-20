# Changelog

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
