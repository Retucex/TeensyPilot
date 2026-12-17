---
id: TASK-7
title: Move the arming gate into the core; telemetry carries mix and motor commands
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:28:45Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-6
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 7000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Per decision-1: MotorCommands are stop whenever Disarmed, computed in the core; the ESC driver no longer gates. TelemetryFrame carries both the mix and the motor commands. Add a static_assert on the pilot side for the frame size. This is the one behaviour change in the refactor. Spec: motor-output, telemetry-frame.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Test: Disarmed with full stick gives all-stop motor commands and a non-zero mix
- [x] #2 Frame size static_assert in place
- [x] #3 bench and flight build
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot dcbd9db: step gates motors (stop = ESC_STOP_US, still 0 for TASK-8 to fix); writeMotors no longer gates. TelemetryFrame.motors; radio Data gains four commands at the end (120 bytes) with static_assert(sizeof(Data) == 120), checked to fail on a wrong size; serial log appends mfl,mfr,mbl,mbr. 49 native tests pass; bench and flight build. BaseRadio still decodes 92 bytes: TASK-12.
<!-- SECTION:FINAL_SUMMARY:END -->
