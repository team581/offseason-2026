# Speed and command limits

- Implementation: `math/DrivetrainLimits`, `VelocityProfiler`, `JointReference`, `VectorLimiter`.
- Inputs: robot dimensions and motors, carpet calibration, segment caps, measured motion, and heading plan.
- Segment caps can lower modeled limits; positive infinity uses the robot limit.

## Speed profile

- Sample the path at fixed distance intervals, piece boundaries, goal anchors, and heading nodes.
- Limit speed using curvature, goal passage speed, heading demand, and each module's limits.
- Run a backward braking pass, then a forward acceleration pass. Each step checks every module at both ends in closed form; there is no search.
- A heading over progress turns at `θ' * v`, so each wheel moves along `t + θ' * e` and is pushed with `A * a + B * v²`; its limits are intervals in path acceleration.
- Off the robot loop, `JointReference` runs the same profile over the whole path from rest. It tries a few ways of spreading each turn and keeps the fastest; the authored one is always tried, so the result is never slower.
- Whole paths use at least 16 intervals, so very short paths are timed correctly.
- Evaluate ahead using drive response lag and loop period.
- Blend path tracking into terminal position correction near a stop or closed gate.

## Starting while moving

- Implementation: `math/EntryMotion`, followed by `Follower.enter`.
- A path is a shape, so it can't turn a velocity around. Before the path, the robot changes the velocity it has into one that points at the first goal.
- The quickest change is a straight line between the two velocities, so the robot pushes in one direction at full traction. It passes through zero only when it has to go straight back.
- Try a row of end speeds and re-aim each one until it points at the first goal from where it ends. Keep the one with the shortest estimated time for the whole segment; ties within 30 ms go to the faster one.
- Close to the first goal and roughly driving at it, there is no room to aim at it without nearly stopping. If it is quicker, the robot starts on the path right away and the path steers it back.
- A goal the robot is already within `within` of counts as passed. If it is quicker, the path joins the line to the next goal halfway along instead of going back to it. This matters when switching segments on the way, ex. when the mechanism is ready before the wait point.
- From rest, or when already driving at the first goal, there is nothing to change and the path starts at the robot.
- It uses 97% of `frictionLimit` for slowing down too, instead of `maxBrakingDeceleration`. That number makes stops land where they should; here the robot isn't stopping, and slowing down slips no sooner than speeding up. A segment's own braking cap still applies.
- The heading is held until the path takes over.
- It is planned on the robot loop. While the path isn't ready, the robot keeps speeding up toward the first goal, and would stop 30 cm short of it.

## Limits

- Braking magnitude comes from calibration, capped by the segment.
- Motor acceleration depends on speed, motor data, current, and the modeled electrical losses.
- Each module is limited on its own. Module `i` sits at field-frame lever `e = perp(R(heading) * r)`; its wheel moves at `v + ω * e` and is pushed with `a + c * α * e`, where `c` is the inertia share. Units are acceleration (force over a quarter of the mass).
  - Speed: `|v + ω * e| <= maxWheelSpeed`.
  - Traction: `|a + c * α * e| <= friction`.
  - Motor: force along the wheel `<= moduleMotor(wheel speed)`.
  - Steering: the wheel's direction, robot relative and modulo 180°, changes at most `steerRate * dt`. `steerRate` is half the steer motor's free speed. Below 0.05 m/s a wheel does not steer.
- Corner speed also follows the lateral acceleration limit: `v² * |curvature| <= lateral`, and the path direction changes at most `turnRate`.
- Each loop: the planned turn first, then translation, then heading correction with what each module has left.
- `VectorLimiter` projects the requested velocity onto the top speed, braking, and each module's traction, speed, motor, and steering limits. It weighs sideways error 3× speed error, so a limited command slows along its line instead of turning off it. Steering is dropped only when nothing else fits with the turn held.
- `ModuleAudit` checks a commanded step against the same limits; the preview counts failures and warns `MODULE_LIMIT_EXCEEDED`.
- If measured motion makes those constraints infeasible, report it and use the existing recovery command.

## Tuning

- Edit existing values in `TrailblazerConfig`; see the [authoring guide](../../../../../../../../docs/guides/writing-autos.md#tuning).
- Translation P is derived from response time. Heading uses the carpet's P and D.
- Keep model constants in the math classes; change them only when changing the model intentionally.

## Predicting the wheels

- `math/ModuleResponse` predicts the next few loops from where the wheels point now: each wheel has to steer before it can push.
- `MotionPrediction` runs it every loop on the robot and logs how wrong it was, as `Trailblazer3/Prediction/*`.
- **It only observes.** No command, limit, or plan reads it. It hasn't been checked on a real robot, and in the preview its benefit disappears when the assumed lag is 20% too long.
- Before using it to drive, compare `PositionError` with `ChassisPositionError` in logs from a real robot on carpet.
