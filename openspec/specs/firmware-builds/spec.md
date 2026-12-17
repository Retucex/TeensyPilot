# firmware-builds Specification

## Purpose

Defines the firmware build profiles and which hardware each one drives, so a desk build cannot drive the motors.

## Requirements

### Requirement: The bench build cannot drive the motors
The `bench` build SHALL read the IMU and write the serial log, and SHALL contain no motor output, RC input or radio.

#### Scenario: Flash a bench build
- **WHEN** a `bench` build runs on a craft with ESCs attached
- **THEN** no pulse is ever sent to the ESC pins

### Requirement: The flight build drives the full craft
The `flight` build SHALL add RC input, ESC output and the radio to what `bench` does.

#### Scenario: Flight build
- **WHEN** a `flight` build is armed from the transmitter
- **THEN** the motors follow the motor commands and telemetry goes out by radio

### Requirement: Host tests run without hardware
The `native` build SHALL run the flight core's tests on the development machine with no board attached.

#### Scenario: Run the tests
- **WHEN** the pilot runs the native tests with no board connected
- **THEN** the flight core's tests build and run on the PC

### Requirement: GPS is off unless switched on
Both device builds SHALL leave GPS out unless its own build switch is set.

#### Scenario: Default builds
- **WHEN** `bench` or `flight` is built with default settings
- **THEN** the GPS is not initialised or read
