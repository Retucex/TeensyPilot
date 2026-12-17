# Proposal: pilot2.0 flight core

Shaped in a grilling session on 2026-12-11; the idea doc is `knowledge/ideas/pilot2-flight-core-refactor.md` in the workspace, terms are in `GLOSSARY.md`, and `decision-1` records where the arming gate lives.

## Problem Statement

The pilot2.0 flight controller is one untested file of globals. Before switching the radio, RC receiver and motors back on, the pilot has no way to check the attitude control or the arming rule except by powering a craft with propellers on. Reading the code shows real faults waiting for that moment: ESCs are sent a 0 µs pulse to stop, setpoints are truncated to whole degrees, the integral term ignores loop timing, and the telemetry frame no longer matches what the ground station decodes.

## Solution

The control logic becomes a hardware-independent flight core that runs both on the Teensy and in host-side tests. Each Disarmed state is guaranteed by the core itself, and telemetry shows both what the controller wants (the mix) and what it sends (the motor commands). Separate build profiles make a bench build that cannot drive motors. The faults are then fixed one at a time, each proven by a test.

## User Stories

1. As the pilot, I want every motor to stay stopped whenever the craft is Disarmed, whatever the other inputs say, so that a bench test cannot spin a propeller.
2. As the pilot, I want that rule checked by automated tests on my PC, so that a refactor cannot silently break it.
3. As the pilot, I want ESCs to receive a valid stop pulse at power-up and when Disarmed, so that they arm and stay quiet.
4. As the pilot, I want arming to reset the controller's accumulated history and take the current heading as the heading setpoint, so that the craft does not lurch on arming.
5. As the pilot, I want the yaw stick to command a turn rate and the craft to hold its heading when the stick is centred, so that yaw is predictable.
6. As the pilot, I want pitch and roll setpoints to follow the sticks without truncation to whole degrees, so that small inputs are not lost.
7. As the pilot, I want the integral term to behave the same whatever the loop rate, so that gains do not need retuning when the loop gets faster or slower.
8. As the pilot, I want separate gains per axis, so that yaw can be tuned apart from pitch and roll.
9. As the pilot, I want telemetry to carry both the mix and the motor commands, so that a Disarmed bench log still shows what the controller is doing.
10. As the pilot, I want the ground station to decode exactly the frame the controller sends, so that telemetry is never silently shifted.
11. As the pilot, I want the serial log columns to name the motors in the same order as the telemetry frame, so that logs are not misread.
12. As the pilot, I want a bench build with only the IMU and serial log, so that I can tune on the desk with no motors live.
13. As the pilot, I want a flight build that adds RC, ESCs and the radio, so that the same code flies.
14. As the pilot, I want GPS behind its own switch, off by default, so that unused hardware does not affect the loop.
15. As the pilot, I want every build to compile and every host test to pass at each step, so that I can stop at any commit with working firmware.

## Implementation Decisions

- **Scope:** only the pilot2.0 firmware changes. The tracked legacy sketches are left as they are. The untracked older copy of the controller has been deleted.
- **Flight core:** a library with no Arduino dependency. Its one entry point takes the pilot input, attitude, body rates and dt, and returns the motor commands and a telemetry frame.
- **Inside the core:** small concrete types for the stateful parts (per-axis PID, heading hold, arming state) and free functions for the stateless ones (mix, stick-to-setpoint mapping, angle wrap). Heading hold is its own component, not a setpoint swapped inside the PID.
- **Arming:** the gate lives in the core (decision-1). The core owns the arm-edge reset.
- **Hardware adapters:** thin, with no virtual interfaces; only the core is tested. The main loop reads sensors, steps the core and writes outputs.
- **Config:** one header holds per-axis gains (initially all equal to today's shared values), mixer bias, clamps and the pin map.
- **Timing:** dt is computed once per loop and passed to every core component.
- **Flight mode:** channel 5 is read into the pilot input and has no meaning yet.
- **Build profiles:** `bench` (IMU and serial log), `flight` (adds RC, ESCs, radio), `native` (host tests). GPS has its own switch, off in both device profiles.
- **Telemetry wire format:** one encoding shared by the controller and the ground station's base radio, with explicit packing and a size check at compile time. Until the base radio adopts it, the controller side gets the size check alone.
- **Delivery:** small commits on the repo's `2.0` branch. Baseline first, then build profiles and config, then the core extracted piece by piece, then the core entry point, then the arming gate. Each fault fix follows as its own test-first commit. No PR to `master` until the fixes are in.

## Testing Decisions

- **Seam:** the core's single entry point. Behaviour that matters (arming, the arm-edge reset, heading hold, the mix) is tested through it. The PID and mix also get a few unit tests each.
- **Good tests** check what goes in and out of the core, not its internals, and run on the host in the `native` profile with Unity (PlatformIO's default framework).
- **Characterisation first:** each extracted piece gets tests that pin today's exact output, quirks included. Each later fix flips its own test from red to green, so every behaviour change is visible in the history.
- **Prior art:** none in pilot2.0 (its `test/` folder is empty). The C# solution's NUnit tests are unrelated.
- Hardware adapters are not tested; they are kept too thin to need it.

## Out of Scope

- Giving channel 5 (flight mode) a meaning, or adding an angle/rate mode.
- Using GPS data.
- Changes to the legacy sketches, the C# command center, serial transceiver or visualisation.
- Updating the base radio to the shared wire format beyond what keeps it decoding the frame (follow-up if it grows).
- Retuning gains.

## Capabilities

### New Capabilities

- `motor-output`: when motors may run, and what each motor is sent when they may not.
- `attitude-control`: how pilot input and attitude become per-axis corrections, including heading hold and arming resets.
- `telemetry-frame`: what one telemetry frame contains and how it is encoded for the ground station and the serial log.
- `firmware-builds`: the build profiles and which hardware each one drives.

### Modified Capabilities

None: TeensyPilot had no specs before this change.

## Impact

- Code: `pilot2.0/` only (firmware, its `platformio.ini`, a new core library and host tests). The base radio's frame decoding changes only to match the shared encoding.
- Dependencies: the RF95 radio library is declared explicitly; Unity for host tests.
- Hardware: ESC stop pulse changes from 0 µs to a valid stop value.
