# Spec Delta

## Purpose

Defines how Trailblazer 3 changes are checked without a robot: an audit of commanded motion, a before/after comparison with disturbances, and headless simulation runs.

## ADDED Requirements

### Requirement: Per-module audit

Tests SHALL check every commanded step of a simulated run against each module's speed, traction, and motor limits.

#### Scenario: A step exceeds a limit

- **WHEN** any step in a test run or preview commands a module past a limit without being reported infeasible
- **THEN** the test fails and names the module, the limit, and the time

### Requirement: Before and after comparison

The comparison tool SHALL report, for each auto and alliance, finish time, worst cross-track error, tolerance misses, and minimum keepout clearance against a baseline revision.

#### Scenario: A change makes an auto slower

- **WHEN** an auto finishes later than on the baseline
- **THEN** the comparison reports the auto and the time difference

### Requirement: Disturbance suite

The comparison SHALL also run each auto with a fixed set of disturbances: a push along the path, a push across it, a push back next to a keepout, a spin, a vision position jump, and a vision heading jump.

#### Scenario: Recovery gets worse

- **WHEN** a disturbed run has a later finish, larger cross-track error, more tolerance misses, or less clearance than the baseline
- **THEN** the comparison reports the auto, the disturbance, and the metric

### Requirement: Headless simulation run

An auto SHALL be runnable in full robot simulation without a GUI or a person, producing a log of the run.

#### Scenario: Running an auto from the command line

- **WHEN** the simulation is started headless and autonomous is enabled from the command line
- **THEN** the selected auto runs to the end
- **AND** a WPILOG with commanded and achieved motion is written

### Requirement: Performance report

A change to Trailblazer 3 SHALL come with a report of each auto on each robot before and after the change: drive time, peak speed, worst cross-track error, minimum keepout clearance, worst heading overshoot, heading tolerance misses, error diagnostics, and per-module audit failures.

#### Scenario: Reporting a change

- **WHEN** the comparison is run against a baseline revision
- **THEN** it prints both values and the difference for every metric, auto, and robot
- **AND** it saves the numbers to a file

#### Scenario: Baseline already has an error

- **WHEN** an auto reports an error diagnostic on the baseline
- **THEN** the comparison records the error as a metric and still reports the other autos

### Requirement: Performance does not regress

After a change, no auto on any robot SHALL have a longer drive time, larger cross-track error, less keepout clearance, larger heading overshoot, more heading tolerance misses, or more error diagnostics than before, beyond the stated measurement tolerance.

#### Scenario: Drive time within tolerance

- **WHEN** an auto's drive time after the change is within one loop period of its time before
- **THEN** it counts as not slower

#### Scenario: A metric regresses

- **WHEN** any metric for any auto and robot is worse than before by more than its tolerance
- **THEN** the comparison exits with a failure and names it

### Requirement: Robot reference case

The report SHALL include the Dec 1 rotation test measured on the robot next to the same auto in simulation, so the gap between simulation and robot is visible.

#### Scenario: Comparing simulation to the robot

- **WHEN** the report is produced
- **THEN** it shows drive time, time to reach the final heading, and heading overshoot for the robot log and for the simulated run
