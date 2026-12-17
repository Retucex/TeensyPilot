# Proposal: clamp stick pulses

The idea doc is `knowledge/ideas/clamp-stick-pulses.md` in the workspace; terms are in `GLOSSARY.md`.

## Why

The stick-to-setpoint map extrapolates. A pitch, roll or yaw pulse outside 1000 to 2000 µs asks for more than the configured limit: calibration overshoot asks for slightly more than 45° of tilt, and a lost pulse (`pulseIn()` returns 0) asks for 135°. The host tests pin that today (`test_a_lost_pulse_maps_far_outside_the_angle_limits`).

## What Changes

Decisions: none.

- The pitch, roll and yaw stick pulses are clamped to the stick range (`STICK_MIN_US` to `STICK_MAX_US`) before the linear map, so no setpoint exceeds `MAX_TILT_ANGLE` or `YAW_RATE_MAX`.
- Inside the stick range, behaviour is unchanged.
- The characterisation test for a lost pulse flips: it now reads as full deflection, at the limit.

## Capabilities

### New Capabilities

None.

### Modified Capabilities

- `attitude-control`: the pitch, roll and yaw setpoints stay within their configured limits for any stick pulse.

## Impact

- Code: `pilot2.0/lib/flight_core/src/setpoint.cpp` (`groma:teensypilot-pilot2-0-lib-flight-core-src-setpoint-09f9f608`) and its host test.
- Hardware: none; host tests only.

## Out of Scope

- Throttle: it feeds the mix, and the motor output range already limits it.
- Signal loss: a lost pulse still reads as full deflection. A failsafe that detects it is a separate change.
