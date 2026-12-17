---
id: TASK-3
title: Extract mix, setpoint mapping and angle wrap into flight_core
status: Done
assignee: []
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:24:42Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-2
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 3000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Create pilot2.0/lib/flight_core/ with no Arduino.h. Move the mix, stick-to-setpoint mapping and angle wrap there as free functions. Characterisation tests pin today's output exactly, including the integer map() truncation. main.cpp calls the new functions.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Characterisation tests for mix, mapping and wrap pass in native
- [x] #2 bench builds and its output is unchanged
<!-- AC:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
2026-12-11: AC #2 was ticked after comparing compiled code; no board was connected. Confirm with a bench run on the board.

2026-12-14: owner: no hardware check needed; these slices test the factory.
<!-- SECTION:NOTES:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 8b2a61b: lib/flight_core (no Arduino) with computeMix, stickToAngleSetpoint/stickToYawRate (exact copy of Teensy's integer map), wrapHeading/wrapAngleError; main.cpp calls them. 19 new characterisation tests (22 total) pass in native; host cross-check against Teensy's map() has 0 mismatches over -500..3500 us. Bench output unchanged, shown by matching arithmetic and the same single fused op in loop(), not by a hardware capture. The core reads config.h through -I include; decoupling it and passing Mix through main.cpp are left for TASK-6.
<!-- SECTION:FINAL_SUMMARY:END -->
