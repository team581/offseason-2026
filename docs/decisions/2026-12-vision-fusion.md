# Vision fusion and trust factor

> Merged in [PR 246](https://github.com/team581/offseason-2026/pull/246). "Currently" and "today" below mean the code before it.

Contains:
  - The issue with our current std dev solution
  - How to fix it
  - Calibration
  - What I tried in log replay

## We do too much right now

Currently, the robot calculates "how off" the pose estimate is three separate ways:

- Each camera frame gets a deviation from a formula, in [`Vision.java`](../../offseason-bot/src/main/java/frc/robot/vision/Vision.java).
- That deviation is multiplied by a fudge factor, in [`Localization.java`](../../offseason-bot/src/main/java/frc/robot/localization/Localization.java).
  - This is so that three cameras seeing a tag pull as hard as one.
  - Assumes every camera saw the tag. When only one did, that frame pulls too little.
- A separate score is kept, with its own history, that the pose never uses, in [`TrustFactor.java`](../../offseason-bot/src/main/java/frc/robot/localization/TrustFactor.java).

Our pose is still bad:

- Each Spot camera sends a frame to the estimator every loop, so the pose is basically "whatever the last frame said".

## My solution

A **deviation** is how wrong a position could be: ±0.1 m means the real X and the real Y are each within 10 cm about 2 times out of 3. The robot keeps two:

- `frameDeviation` for each camera frame in [`Vision.java`](../../offseason-bot/src/main/java/frc/robot/vision/Vision.java).
- `trustFactor` for the robot pose.

Each loop, in [`Localization.java`](../../offseason-bot/src/main/java/frc/robot/localization/Localization.java):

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
   | σs | A fixed setting in the estimator, 0.1 m | `TRANSLATION_STD_DEV` in [`Swerve.java`](../../offseason-bot/src/main/java/frc/robot/swerve/Swerve.java) |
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

## Calibration

- Log `Vision/Spot/DeviationCheck` with DogLog: the distance between two cameras' frames from the same moment ÷ `√(frameDeviation₁² + frameDeviation₂²)`.
- If it's above 1.5 more than a third of the time, raise `MIN_STD_M` (close tags) or `STD_PER_RANGE_SQUARED` (far tags) in [`Vision.java`](../../offseason-bot/src/main/java/frc/robot/vision/Vision.java), and if it's almost never above 1.5, lower them.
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
