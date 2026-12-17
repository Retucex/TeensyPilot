# telemetry-frame Specification

## Purpose

Defines what one telemetry frame contains and how it is encoded, so the ground station and serial logs always read what the controller sent.

## Requirements

### Requirement: A frame carries the full controller state
Each telemetry frame SHALL contain the attitude, body rates, per-axis controller terms, pilot input, the mix and the motor commands.

#### Scenario: Disarmed bench log
- **GIVEN** the controller is Disarmed and tilted on the bench
- **WHEN** a telemetry frame is produced
- **THEN** it shows a non-zero mix and motor commands of stop

### Requirement: Controller and ground station share one encoding
The frame SHALL be encoded with explicit packing to a fixed size defined once and used by both the controller and the base radio. A build whose frame size differs from the declared size SHALL fail.

#### Scenario: A field is added on one side only
- **WHEN** a field is added to the frame without updating the declared size
- **THEN** the controller build fails

#### Scenario: Ground station decodes a frame
- **WHEN** the base radio receives a frame from the controller
- **THEN** every field decodes to the value the controller sent

### Requirement: Serial log columns follow the frame
The serial log SHALL name its columns from the same field list as the frame, with the motors in the frame's order.

#### Scenario: Motor column order
- **WHEN** the serial log header is printed
- **THEN** the motor columns are in the same order as the motors in the frame (front-left, front-right, back-left, back-right)
