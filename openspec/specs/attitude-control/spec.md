# attitude-control Specification

## Purpose

Turns pilot input, attitude and body rates into per-axis corrections, including heading hold and the resets that make arming smooth.

## Requirements

### Requirement: Pitch and roll sticks set angle setpoints without truncation
The pitch and roll sticks SHALL map linearly to angle setpoints within the configured limits, keeping fractions of a degree. A stick pulse outside the stick range SHALL be treated as the nearest end of the range, so the angle setpoint never exceeds the configured maximum angle.

#### Scenario: Small stick deflection
- **WHEN** the pitch stick moves a small amount that corresponds to 0.4°
- **THEN** the pitch setpoint is 0.4°, not 0°

#### Scenario: Full deflection
- **WHEN** the roll stick is at full deflection
- **THEN** the roll setpoint is the configured maximum angle

#### Scenario: Pulse beyond the stick range
- **WHEN** the roll stick pulse is above the stick range's maximum
- **THEN** the roll setpoint is the configured maximum angle, as at full deflection

#### Scenario: Lost pulse
- **WHEN** the pitch stick pulse reads 0 µs
- **THEN** the pitch setpoint is the configured maximum angle, not beyond it

### Requirement: Yaw uses heading hold
The yaw stick SHALL command a turn rate that moves the heading setpoint; with the stick centred the heading setpoint SHALL stay where it is. The heading setpoint SHALL wrap within a full circle. A yaw stick pulse outside the stick range SHALL be treated as the nearest end of the range, so the commanded turn rate never exceeds the configured maximum.

#### Scenario: Stick centred
- **GIVEN** the craft is Armed with the yaw stick centred
- **WHEN** the craft is pushed off its heading
- **THEN** the heading setpoint is unchanged and the yaw correction acts to return to it

#### Scenario: Turning past north
- **GIVEN** the heading setpoint is 359°
- **WHEN** the pilot applies right yaw for long enough to turn 2°
- **THEN** the heading setpoint is 1°

#### Scenario: Yaw correction takes the short way round
- **GIVEN** the heading setpoint is 1° and the heading is 359°
- **WHEN** the controller steps
- **THEN** the yaw error is +2°, not −358°

#### Scenario: Yaw pulse beyond the stick range
- **WHEN** the yaw stick pulse is above the stick range's maximum
- **THEN** the commanded turn rate is the configured maximum, as at full deflection

### Requirement: Arming resets the controller
On the step where the controller becomes Armed, it SHALL clear every axis's accumulated history and set the heading setpoint to the current heading.

#### Scenario: Arm after being moved on the bench
- **GIVEN** the controller has been Disarmed while the craft was rotated, building error history
- **WHEN** the arm switch requests Armed
- **THEN** the integral terms are zero and the heading setpoint equals the current heading

### Requirement: The integral term is independent of loop rate
The integral term SHALL accumulate error multiplied by elapsed time, limited to the configured clamp, so the same error held for the same time gives the same integral at any loop rate.

#### Scenario: Two loop rates
- **GIVEN** a constant 5° pitch error held for 1 s
- **WHEN** the controller runs once at 100 Hz and once at 1000 Hz
- **THEN** the pitch integral term is the same in both runs

#### Scenario: Clamp
- **WHEN** a large error is held long enough to exceed the integral clamp
- **THEN** the integral term stays at the clamp

### Requirement: Each axis has its own gains
Pitch, roll and yaw SHALL each use their own proportional, integral and derivative gains from configuration.

#### Scenario: Yaw tuned apart
- **GIVEN** yaw's proportional gain is configured differently from pitch's
- **WHEN** both axes see the same error
- **THEN** their proportional terms differ by the ratio of the gains
