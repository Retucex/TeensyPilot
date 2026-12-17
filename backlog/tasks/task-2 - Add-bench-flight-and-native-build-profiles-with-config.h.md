---
id: TASK-2
title: Add bench, flight and native build profiles with config.h
status: Done
assignee: []
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-12T01:31:13Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-1
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 2000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Replace the teensy41 env with bench (IMU + serial log), flight (adds RC, ESCs, radio) and native (Unity host tests). Feature flags ENABLE_MOTORS, ENABLE_RC, ENABLE_RADIO, ENABLE_GPS; GPS off in both device envs. Declare RH_RF95 in lib_deps. Move gains (per axis, all equal to today's values), mixer bias, clamps and pins into config.h. Behaviour unchanged. Spec: firmware-builds.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 bench and flight both build
- [x] #2 native runs at least one Unity test on the host
- [x] #3 bench contains no motor, RC or radio code (flags absent)
- [x] #4 bench serial output matches the baseline
<!-- AC:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
2026-12-11: AC #4 was ticked after comparing compiled code; no board was connected. Confirm with a bench run on the board against a baseline capture.
<!-- SECTION:NOTES:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 3f27e6f: bench/flight/native envs, ENABLE_MOTORS/RC/RADIO/GPS flags, include/config.h (per-axis gains, MOTOR_BIAS + MotorIndex, clamps, pins), one native Unity test of config values. Verified: both device envs build; native 3/3 pass; bench ELF has no Servo/RH_RF95/pulseIn/writeMotors/readChannelInputs/GPS symbols. AC#4 checked without hardware: printSerialDebug and getOrientation disassemble identically to baseline; PID arithmetic unfused and same order. A desk run against the old log is still worth doing. Flight now drives ESCs with the known 0 us stop pulse until TASK-8.
<!-- SECTION:FINAL_SUMMARY:END -->
