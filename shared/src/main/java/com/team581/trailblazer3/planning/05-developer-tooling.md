# Developer tooling

- Author Java segments with `Trailblazer.segment(id)` and the existing fluent builder.
- Use `CompAutoField.fromRed` or `fromBlue` for any auto; both produce blue-frame poses.
- `AutoSegment.forAlliance` converts the segment before activation.
- Robot and desktop code share the field keepouts and calibration defaults.

## Preview

- `WarmPreviewWorker` compiles an edited auto into an overlay and runs `PreviewRunner`.
- The worker stays alive between requests and cancels superseded requests.
- `PreviewRunner` uses the same path builder and follower as the robot.
- The preview plant models response lag; it does not run mechanisms or the bump tracker.
- Source spans connect preview points to Java lines and resolve cursor-selected segments.
- The payload includes path geometry, waypoints, trajectory, markers, heading arrivals, clips, diagnostics, and expected motion.
- Expected motion runs the real follower against `math/ModuleResponse`, starting from chosen wheel directions. See [Expected motion](../../../../../../../../tools/vscode-trailblazer-preview/README.md#expected-motion).

## Obstacle clips

- A planned clip is where the planned path puts the bumpers into a hard keepout or past the field wall. TURN clips clear if the turn were finished at either end of the overlap; PATH clips need the path moved.
- A simulated clip is where the simulated robot touches an obstacle while the planned path is clear: tracking error, or a disturbance.
- The preview draws a red dot at first contact and the overlapping path in red. Clicking a dot zooms to the contact, and `Fix…` offers up to three edits, each checked by running the edited auto. Nothing changes until `Apply`; Undo is in the notification and the card.
- Planned clips appear in the Problems panel and as robot faults. `AutoClipsTest` fails `:comp-bot:test` if any comp-bot auto clips for either alliance or robot profile.

## Commands

```sh
./gradlew :comp-bot:previewAuto -Pauto=RightTrenchAuto -Palliance=Red
python3 tools/compare_tb3.py --auto RightTrenchAuto --auto LeftTrenchAuto
```

- The comparison tool builds the working tree and an isolated copy of the chosen Git revision.
- Cached branch builds avoid rebuilding unchanged code.
- A source-only overlay is insufficient when shared math or config has changed.
- See the [verification notes](06-verification-simulation-and-ci.md#compare-changes) for options.
