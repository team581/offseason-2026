# Teleop auto align goals

For how auto align works today, see [Writing TB3 autos](writing-autos-tb3.md#auto-align-targets).

## Holistic goals

Create a teleop auto align to demo and improve Trailblazer 3 teleop driver assistance functionality. End goal is to get to a point where none of the code for auto align is "getting around" something to make it work with TB3.

## Inspiration

This should mostly match the 2025 offseason bot auto align idea-wise. Exact implementations will differ. End goal is that TB3 enables implementation to be less code than 2025.

## Goals for this implementation

- Get a working auto alignment system that I can test on comp bot and improve
- Use simple state machines to manage alignment poses
- Don't need to "precompute" every path in disabled or something
- Make adjustments to current TB3 teleop support to match requested functionality while upholding TB3 performance from autonomous
- Repeat 100% of the code used in autonomous, including interpolated requests and force feed forwards
- Support dynamic goals with clear ways to improve
- Reuse all logging between autonomous and teleop to analyze performance

## Non-Goals

- Changing TB3 auto performance or diff of auto timing
- Writing a new follower specific to teleop
- Adding intensive replanning features just to make dynamic goals work better

## Controls

- One button that you hold on the operator controller, and based on where it is it will choose something to align to
- Choose whatever is free

## Alignment targets

- Align to whichever is closest
  - Front of hub
  - Right trench
  - Right climb tower (**not implemented**: `CompAutoField.RIGHT_CLIMB_POSE` exists, but no target uses it)

## Waiting mechanisms

- Move the hood slowly with motion magic to replicate a mechanism that's moving
  - States will use this to determine when its safe to fully align

## Auto Align Manager States

- ALIGNED
  - End goal, aligned at the end of the path
- WAITING
  - waiting for mechanisms, holds at a "before" point
- FAILED
  - the path couldn't be planned; holds still until the button is pressed again
