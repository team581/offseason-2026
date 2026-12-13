# Test Trailblazer 3 on different robots

An agent should be able to run the same auto on different simulated robots, find where it struggles, and repeat any failed test without editing Java.

## First release

### 1. Test different drivetrains

- Extend `tools/compare_tb3.py` and the existing preview. Start with 581, 9991, and 9981.
- Give each test two profiles. One describes the robot Trailblazer expects. The other describes how the simulated robot moves. Use the same profile by default.
- Add light, heavy, and different swerve setups. Vary mass, turning inertia, motors, wheel size, drive and steering ratios, and response lag.
- Test both matching and mismatched profiles. For example, keep Trailblazer at 55 ms of lag and run the simulated drive at 55, 75, and 95 ms.

### 2. Check the full comp bot

Add a headless simulation command using `wpilib-simulator` and the existing Phoenix simulation. Select the auto and alliance while disabled. Check the start pose, enable autonomous, and always disable on exit. Save the WPILOG.

## Done when

- One documented command runs all preview cases on both alliances. Another repeats one case.
- The report includes the inputs, drive time, peak path error, heading misses, and minimum clearance. Flag regressions against each case’s baseline.
- Default preview results and real robot behavior stay unchanged.
- The full comp-bot rotation test reaches `AT_GOAL` and `DONE`. Fail on a wrong auto, timeout, or keepout violation.

## Follow-up

Add MapleSim as an optional physics engine for wheel slip, battery sag, and collisions. Compare its actual pose with the robot’s estimated pose.
