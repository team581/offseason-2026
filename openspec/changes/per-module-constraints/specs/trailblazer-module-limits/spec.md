# Spec Delta

## Purpose

Defines the physical limits Trailblazer 3 keeps each swerve module within, and how translation and rotation share them.

## ADDED Requirements

### Requirement: Per-module limits

Every commanded step SHALL keep each module within its wheel speed limit, its traction limit, its motor limit, and its steer rate limit. The traction and motor limits SHALL be applied to the force the robot commands for that module from the chassis acceleration and turn acceleration.

#### Scenario: Turning while driving at top speed

- **WHEN** the robot is commanded to translate and rotate at once
- **THEN** no module's speed exceeds the usable wheel speed
- **AND** no module's commanded force exceeds traction

#### Scenario: Measured motion is already outside the limits

- **WHEN** the measured motion cannot be brought inside the limits in one loop
- **THEN** the step is reported as infeasible
- **AND** the recovery command is used

### Requirement: Steering limit

The planned motion SHALL NOT require any module to change direction faster than its steer motor allows.

#### Scenario: Turning while driving

- **WHEN** a planned turn while driving would sweep the slowest module's direction faster than the steer limit
- **THEN** the planned speed is lowered until it fits

### Requirement: Launch waits for the wheels

When a segment starts with the modules pointing away from the launch direction, the planned motion SHALL start after the time the modules need to align, without a later catch-up.

#### Scenario: Wheels are 90 degrees off at the start

- **WHEN** a segment starts from rest with the modules 90 degrees from the launch direction
- **THEN** the heading and speed references start after the alignment time
- **AND** the robot is not behind its references once it is moving

#### Scenario: Wheels already aligned

- **WHEN** a segment starts with the modules within tolerance of the launch direction
- **THEN** the motion starts on the first loop

### Requirement: No new robot parameters

The limits SHALL be calculated from the existing robot and carpet configuration.

#### Scenario: Configuring a new robot

- **WHEN** a robot is configured with mass, inertia, module positions, motors, and carpet numbers
- **THEN** all per-module limits are available without further tuning values

### Requirement: Direction-aware sharing

The capacity left for translation while rotating SHALL depend on the direction of travel relative to the modules, not on a fixed share.

#### Scenario: Same turn, two travel directions

- **WHEN** the robot makes the same planned turn while driving along a robot axis and while driving along a module diagonal
- **THEN** the planned translation speed along the axis is at least as high as along the diagonal

### Requirement: Path shape is unchanged

Changing the limits SHALL NOT change the planned translation geometry of any segment.

#### Scenario: Comparing an auto before and after

- **WHEN** the same auto is planned before and after this change
- **THEN** the planned lines and fillets are identical

### Requirement: Order of priority in a loop

When a loop cannot fit everything, the planned turn SHALL be kept first, then translation, then heading correction.

#### Scenario: Robot is spun by a hit while cornering

- **WHEN** heading correction and cornering together exceed a module's limits
- **THEN** the translation command stays on the planned speed and direction
- **AND** heading correction uses only what each module has left

### Requirement: Heading target does not go backward

A heading planned over path progress SHALL NOT move back toward an earlier heading when the robot is pushed backward along the path.

#### Scenario: Pushed back mid-turn

- **WHEN** the robot is pushed back along the path during a scheduled turn
- **THEN** the heading target holds its furthest value until the robot passes its furthest progress again

### Requirement: Turns stop on the target heading

A turn SHALL end within the goal's heading tolerance without first passing outside it, on a drive that responds later than commanded.

#### Scenario: Half turn while strafing to a stop

- **WHEN** the robot turns 180 degrees while driving 3 m to a stop on a lagged drive
- **THEN** the heading never goes past the target by more than the heading tolerance

#### Scenario: Robot falls behind during spin-up

- **WHEN** the robot's yaw lags the heading reference during a turn
- **THEN** the commanded turn rate may exceed the reference rate to close the gap
- **AND** braking begins early enough for the robot's measured yaw rate
