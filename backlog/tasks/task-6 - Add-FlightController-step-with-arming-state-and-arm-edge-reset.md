---
id: TASK-6
title: Add FlightController::step with arming state and arm-edge reset
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:27:43Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-5
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 6000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Add the core entry point step(PilotInput, Attitude, BodyRates, dt) returning MotorCommands and TelemetryFrame. It owns the axis controllers, heading hold and arming state; on becoming Armed it clears PID history and snaps the heading setpoint to the current heading. Channel 5 is read into PilotInput, unused. main.cpp becomes read sensors, step, write outputs. Specs: attitude-control (arming reset), motor-output (arm switch).
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Tests through step cover start-up Disarmed, arming and the arm-edge reset
- [x] #2 bench builds and its output is unchanged
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 722c4ef: FlightController::step(PilotInput, Attitude, BodyRates, dt) -> StepResult {MotorCommands, TelemetryFrame}; owns the PIDs, heading hold and arming; main.cpp reads, steps, writes. Motor commands still equal the mix (gate stays in writeMotors until TASK-7). 7 tests through step (45 in native). Host comparison vs the previous loop: 0 mismatches over 3M steps. The core still reads config.h directly (TASK-3's deferred decoupling): no spec needs it, so left as is.
<!-- SECTION:FINAL_SUMMARY:END -->
