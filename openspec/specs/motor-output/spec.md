# motor-output Specification

## Purpose

Decides when the motors may run and what each motor is sent, so that a Disarmed craft can never spin a propeller.

## Requirements

### Requirement: Disarmed keeps every motor stopped
While the controller is Disarmed, every motor command SHALL be stop, whatever the throttle, attitude or mix.

#### Scenario: Throttle up while Disarmed
- **GIVEN** the controller is Disarmed
- **WHEN** the pilot applies full throttle and full pitch, roll and yaw stick
- **THEN** every motor command is stop

#### Scenario: Mix still computed while Disarmed
- **GIVEN** the controller is Disarmed and the craft is tilted
- **WHEN** the controller steps
- **THEN** the mix reflects the corrections while every motor command is stop

### Requirement: Armed motors follow the mix
While the controller is Armed, each motor command SHALL equal that motor's mix value, limited to the configured output range.

#### Scenario: Armed hover
- **GIVEN** the controller is Armed and level with no stick input
- **WHEN** the controller steps
- **THEN** each motor command equals its mix value

#### Scenario: Mix above the output range
- **GIVEN** the controller is Armed
- **WHEN** a motor's mix value exceeds the configured maximum
- **THEN** that motor command is the configured maximum

### Requirement: Stop is a valid ESC stop pulse
Stop SHALL be sent to the ESCs as the configured stop pulse width (about 1000 µs), never as 0 µs, from power-up onwards.

#### Scenario: Power-up
- **WHEN** the flight build powers up and before the first control loop runs
- **THEN** every ESC receives the stop pulse

#### Scenario: Disarm in flight build
- **GIVEN** the controller is Armed
- **WHEN** the pilot moves the arm switch to Disarmed
- **THEN** every ESC receives the stop pulse, not 0 µs

### Requirement: The arm switch selects Armed or Disarmed
The controller SHALL be Armed only while the arm switch requests Armed, and SHALL start Disarmed.

#### Scenario: Start-up
- **WHEN** the controller starts
- **THEN** it is Disarmed

#### Scenario: Pilot arms
- **GIVEN** the controller is Disarmed
- **WHEN** the arm switch requests Armed
- **THEN** the controller is Armed on that step
