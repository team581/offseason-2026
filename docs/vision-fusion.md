# Vision fusion and trust factor

Contains:
  - The issue with our current std dev solution
  - How to fix it
  - Calibration
  - What I tried in log replay
  - One measurement per loop, and its replay at 600 frames a second

## We do too much right now

Currently, the robot calculates "how off" the pose estimate is three separate ways:

- Each camera frame gets a deviation from a formula, in [`Vision.java`](../offseason-bot/src/main/java/frc/robot/vision/Vision.java).
- That deviation is multiplied by a fudge factor, in [`Localization.java`](../offseason-bot/src/main/java/frc/robot/localization/Localization.java).
  - This is so that three cameras seeing a tag pull as hard as one.
  - Assumes every camera saw the tag. When only one did, that frame pulls too little.
- A separate score is kept, with its own history, that the pose never uses, in `TrustFactor.java` (since replaced by [`VisionCorrection.java`](../offseason-bot/src/main/java/frc/robot/localization/VisionCorrection.java)).

Our pose is still bad:

- Each Spot camera sends a frame to the estimator every loop, so the pose is basically "whatever the last frame said".

## My solution

A **deviation** is how wrong a position could be: ±0.1 m means the real X and the real Y are each within 10 cm about 2 times out of 3. The robot keeps two:

- `frameDeviation` for each camera frame in [`Vision.java`](../offseason-bot/src/main/java/frc/robot/vision/Vision.java).
- `trustFactor` for the robot pose.

Each loop, in [`Localization.java`](../offseason-bot/src/main/java/frc/robot/localization/Localization.java):

1. Odometry drift is added: `trustFactor += 0.05 × meters driven`. This is the constant we use today.
2. Each frame, oldest first, is sent to the estimator with a std dev of `0.1 × frameDeviation² / trustFactor²`. This makes the estimator move the pose by `gain = trustFactor² / (trustFactor² + frameDeviation²)`.
   - A ±0.05 m pose moves 0.25% of the way to a ±1 m frame. A ±0.5 m pose moves 99% of the way to a ±0.05 m frame.
   - A frame older than one already sent is dropped, because the estimator deletes newer corrections when it gets an older one.

   <details>
   <summary>Why this calculation</summary>

   **Variables**

   | Symbol | Meaning | In the code |
   | --- | --- | --- |
   | T | How wrong the pose could be, in meters | `trustFactor` |
   | V | How wrong the frame could be, in meters | `frameDeviation` |
   | g | How far the pose should move toward the frame, from 0 (not at all) to 1 (all the way) | `gain` |
   | σs | A fixed setting in the estimator, 0.1 m | `TRANSLATION_STD_DEV` in [`Swerve.java`](../offseason-bot/src/main/java/frc/robot/swerve/Swerve.java) |
   | σv | The std dev we pass with each frame | the std dev given to `addVisionMeasurement` |
   | K | How far the estimator actually moves the pose, from 0 to 1 | inside the estimator |

   **Pose Estimator:**

   WPILib's `PoseEstimator.java` uses `K = σs² / (σs² + √(σs² σv²))`, which simplifies to:

   `K = σs / (σs + σv)`

   This doesn't account for the robot's deviation (T), so the estimator changes the pose the same amount whether the **current robot pose** is good or bad.

   **Fix:**

   The new pose is `(1 − g) × old pose + g × frame`. If the two errors are independent, its variance is:

   `E(g) = (1 − g)² T² + g² V²`

   Setting `dE/dg = −2(1 − g) T² + 2g V² = 0` and solving for g gives the smallest error:

   `g = T² / (T² + V²)`

   An unsure pose (large T) moves almost all the way. An unsure frame (large V) barely moves it.

   **Part 3: making the estimator do that**

   We choose σv, so we set `K = g` and solve for it:

   `σs / (σs + σv) = T² / (T² + V²)` → `σv = σs × V² / T²`

   With σs = 0.1, that is `0.1 × frameDeviation² / trustFactor²`. If T = V, then σv = 0.1 and K = 0.5: the pose moves halfway.

   </details>

3. After each frame, `trustFactor = min(trustFactor, frameDeviation + 0.05 × meters driven since the frame was captured)`, so an equally good next frame pulls about halfway.
   - The frame describes the pose when it was captured, so drift since then still counts. Frames are at most 0.25 s old, so the speed now stands in for the speed since capture.

   <details>
   <summary>Why the min</summary>

   The combined deviation would be `T × V / √(T² + V²)`, which shrinks with every frame. We use `min(T, V)` instead, because a camera's error is mostly a fixed offset that more frames don't average away.

   </details>

`isTrustworthy()` and `isLost()` read `trustFactor`. The fudge factor and the separate score are deleted, and no new constants are added.

## One measurement per loop

Sending every frame to CTRE's estimator stops working as Spot gets faster:

- **Frames are dropped.** The estimator deletes newer corrections when it gets an older one, so a frame captured before one already sent is skipped. Cameras have different delays, so at 600 frames a second about 28% of accepted frames were dropped in replay.
- **Every frame pulls about halfway.** Once `trustFactor` is down to a frame's deviation, each equally good frame moves the pose about 50%, so the pose hops between cameras' offsets.

[`VisionCorrection.java`](../offseason-bot/src/main/java/frc/robot/localization/VisionCorrection.java) fixes both while keeping CTRE's odometry and pose:

1. Each frame is compared with **odometry at its own capture time**. The difference, its offset, is how far odometry had drifted then. Drift changes slowly, so offsets from frames captured at different times, in any order, can be combined. Nothing is dropped and each frame keeps its exact timestamp.
2. Each loop, a camera's frames are averaged and count once, since its error is mostly a fixed offset. Different cameras combine, since their offsets are independent.
3. The combined offset moves the correction by `trustFactor² / (trustFactor² + combined²)`, then `trustFactor = min(trustFactor, combined)`, as before.
4. CTRE gets **one** measurement a loop, at the newest odometry sample, with a tiny std dev so it takes it whole: odometry now plus the correction. `getState().Pose`, `samplePoseAt` and everything that reads them see the same pose.
5. A measurement more than 3 deviations away is a surprise. One camera surprised for one loop is ignored; three loops in a row, or two cameras in the same loop, means the robot slipped or was hit, so `trustFactor` jumps to the disagreement and the pose follows the cameras.

Odometry without vision is CTRE's pose minus the corrections sent, so `Vision` compares frames with that (`Localization.odometryAt`).

### Replay

`tools/vision_replay/prepare.py` turns comp match logs into scenarios, and `VisionReplayTest` (skipped unless `VISION_REPLAY_DIR` is set) runs them through the real `Vision` class and both paths, with WPILib's `PoseEstimator` standing in for CTRE's. Comp logs have no wheel positions, so odometry is simulated on the logged path, and there's no Spot data yet, so Spot frames are generated. Median of 8 comp matches:

| Frames | Path | Median error | p95 error | Jitter standing still | Frames dropped |
| --- | --- | --- | --- | --- | --- |
| Real Limelight, about 55/s | Today | 11.6 cm | 66 cm | 2.7 mm | 1.3% |
| | New | 11.6 cm | 65 cm | 2.6 mm | 0% |
| Faux Spot, 300/s | Today | 3.7 cm | 15.6 cm | 7.4 mm | 14% |
| | New | 3.3 cm | 12.9 cm | 2.9 mm | 0% |
| Faux Spot, 600/s | Today | 3.4 cm | 10.0 cm | 8.0 mm | 28% |
| | New | 2.7 cm | 6.8 cm | 2.6 mm | 0% |

In the first 0.1 s after a hit the new path is a little further off (9.6 cm vs 8.3 cm at 600/s), since it waits for cameras to agree; from 0.25 s on it's closer. On real Limelight frames, `Vision`'s deviations are too small while moving (frames are 15 to 20 cm off), for both paths alike.

To rerun:

```bash
python3 tools/vision_replay/prepare.py /tmp/scenarios ~/.cache/fetch-logs/2026/CC/Q9/*.wpilog
```

```bash
VISION_REPLAY_DIR=/tmp/scenarios ./gradlew :offseason-bot:test --tests '*VisionReplayTest' --rerun
```

## Calibration

- Log `Vision/Spot/DeviationCheck` with DogLog: the distance between two cameras' frames from the same moment ÷ `√(frameDeviation₁² + frameDeviation₂²)`.
- If it's above 1.5 more than a third of the time, raise `MIN_STD_M` (close tags) or `STD_PER_RANGE_SQUARED` (far tags) in [`Vision.java`](../offseason-bot/src/main/java/frc/robot/vision/Vision.java), and if it's almost never above 1.5, lower them.
- Why 1.5 and not 1: the check is a distance in X and Y together, so even with correct deviations it's above 1 about 61% of the time. It's above √(2 ln 3) ≈ 1.48 a third of the time.

## What I tried with log replay

I replayed five match logs that use Limes (1 mile of driving) through the normal code, this solution, and four other ideas. Here's the findings:

| Idea | Median error | Jitter per loop, standing still | Off by, 0.1 s after 5 s without vision | Off by, 0.1 s after a surprise hit | Why not |
| --- | --- | --- | --- | --- | --- |
| **This solution** | 0.12 m | 0.045 m | 0.12 m | 0.09 m | |
| Today's code | 0.12 m | 0.063 m | 0.17 m | 0.09 m | Slower to recover after a vision gap, more jitter |
| Sending each frame 10 times | 0.14 m | 0.157 m | 0.16 m | 0.10 m | The pose becomes the last frame |
| Shrinking `trustFactor` with every frame instead of `min` | 0.09 m | 0.005 m | 0.12 m | 0.28 m | 3 times further off after a hit |
| Keeping `trustFactor` and `frameDeviation` as X and Y values | 0.11 m | 0.009 m | 0.13 m | 0.09 m | The gain came from larger deviations, not from direction |
| One solve per loop that down-weights frames that disagree | 0.11 m | 0.018 m | 0.12 m | 0.15 m | Slower to recover after a hit, more code |

## Limits

- **It won't see an error all cameras share**, like a tag in the wrong place, a wrong camera mount or a gyro zeroed crooked.
- **After a hard hit the pose is wrong** until the cameras pull it back.
