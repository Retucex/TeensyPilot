---
type: glossary
title: TeensyPilot glossary
description: Product terms for TeensyPilot; kept here while the repo is at footprint none.
---

# TeensyPilot

Flight controller for a quadcopter: it turns pilot stick commands and sensor readings into motor commands, and reports what it's doing back to a ground station.

## Pilot input

**Throttle**:
The pilot's collective power command, which sets the base output shared by all four motors.
_Avoid_: Speed

**Arm switch**:
The transmitter switch the pilot uses to request Armed or Disarmed.
_Avoid_: Channel 6

**Armed**:
The state in which the controller is allowed to drive the motors.
_Avoid_: Enabled, live

**Disarmed**:
The state in which the controller must keep every motor stopped, whatever the other inputs say.
_Avoid_: Disabled, safe mode

## Attitude control

**Attitude**:
The craft's angular orientation, given as pitch, roll and yaw angles in degrees.
_Avoid_: Orientation

**Body rates**:
The craft's angular velocity about its pitch, roll and yaw axes, as measured by the gyroscope.
_Avoid_: Gyro rates

**Setpoint**:
The value an axis controller is trying to reach: a desired angle for pitch and roll, or a desired heading for yaw.
_Avoid_: Target

**Heading hold**:
The yaw behaviour in which the yaw stick commands a turn rate, and the craft holds its current heading when the stick is centred.
_Avoid_: Yaw lock

**Heading setpoint**:
The heading that heading hold is maintaining. It moves as the pilot applies yaw stick and wraps around within a full circle.

## Motor output

**Mix**:
The combination of throttle with the pitch, roll and yaw corrections that produces one output per motor, before the armed check is applied.
_Avoid_: Raw output

**Motor command**:
The output actually sent to one motor: the mix value when Armed, or stop when Disarmed.
_Avoid_: ESC output, motor signal

## Telemetry

**Telemetry frame**:
One snapshot of the controller's state (attitude, controller terms, pilot input, mix and motor commands), sent to the ground station or printed for logging.
_Avoid_: Packet, data

**Ground station**:
The receiving side of telemetry: the base radio and the desktop tools behind it.
_Avoid_: Base, command center
