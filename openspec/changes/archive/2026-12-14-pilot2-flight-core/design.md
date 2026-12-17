# Design: pilot2.0 flight core

## Context

See proposal.md for why and for the agreed structure (Implementation Decisions); requirements are in `specs/`. Current state that shapes the approach:

- `pilot2.0/src/main.cpp` is untracked on the repo's local `2.0` branch, 418 lines of globals. `lib/` and `test/` are empty. Radio, RC, motors and GPS are commented out.
- `TeensyPilot.BaseRadio/TeensyPilot.BaseRadio.ino` is a tracked Visual Micro sketch that decodes a 92-byte frame; pilot2.0 sends 104 bytes.
- PlatformIO Core 6.1.19 is installed through the VS Code extension at `~/.platformio/penv/bin/pio` (not on `PATH`), with the Teensy toolchain.

## Goals / Non-Goals

- Goal: every commit builds `bench` and passes `native`, so the history is a chain of working firmware.
- Goal: each behaviour change is a separate commit that flips a characterisation test.
- Non-goal: changing control behaviour during extraction, even where it is wrong.
- Non-goal: a hardware abstraction layer or mocks for adapters.

## Decisions

- **One seam, the core's step call.** Tests drive `step(PilotInput, Attitude, BodyRates, dt)` and read `MotorCommands` and `TelemetryFrame`. Alternative: test each class through its own interface. Rejected as the main approach because it pins internals; small unit tests for the PID and mix are kept where a step-level test would be awkward.
- **No virtual interfaces on adapters.** Alternative: interfaces plus fakes for IMU, RC and ESCs. Rejected: one board, thin shims, and the core already holds all the logic worth testing.
- **Characterise, then fix.** Each extraction first pins today's output (0 µs stop, integer `map()`, 10-sample "integral"). Alternative: fix while extracting. Rejected: a failing test could not tell a refactor bug from an intended change.
- **Arming gate in the core** (decision-1). Telemetry gains the motor commands next to the mix.
- **Profiles as PlatformIO envs with build flags** (`-D ENABLE_MOTORS`, `-D ENABLE_RC`, `-D ENABLE_RADIO`, `-D ENABLE_GPS`). `bench` sets none of the output flags, so motor code is not compiled in. Alternative: runtime switches. Rejected: a runtime switch can be flipped by a bug; a missing flag cannot.
- **Shared frame header** in a folder both `pilot2.0` and `TeensyPilot.BaseRadio` include by relative path, with `#pragma pack` (or `__attribute__((packed))`) and `static_assert(sizeof(TelemetryFrame) == N)`. Alternative: a generated schema. Rejected as too heavy for two C++ ends.
- **ESC stop pulse is a config value**, default 1000 µs.

## Risks / Trade-offs

- [Characterisation tests pin float output that differs between host and Teensy] → compare with tolerances, and keep integer quirks (`map()`) exact.
- [`native` needs a host C++ compiler and Unity] → PlatformIO installs Unity; check the host compiler in the first slice.
- [`pio` is not on `PATH`] → call it by full path, or put `~/.platformio/penv/bin` on `PATH` for the session.
- [BaseRadio is built with Visual Micro, not PlatformIO] → the shared header must compile under both; the frame-format slice checks the BaseRadio build or, if that toolchain is absent, says so in the PR.
- [The arming gate commit changes telemetry layout] → it lands together with the frame-size check, so the BaseRadio mismatch is visible, not silent.

## Migration Plan

All work stays on the local `2.0` branch until the fixes are in; then one PR to `master`. Rollback is reverting commits; the tracked legacy sketches are untouched, so `master` keeps flying the old code until the PR merges.
