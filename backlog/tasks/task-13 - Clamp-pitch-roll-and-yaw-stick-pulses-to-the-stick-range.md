---
id: TASK-13
title: Clamp pitch, roll and yaw stick pulses to the stick range
status: Done
assignee:
  - '@claude'
created_date: '2026-12-17T19:39:22Z'
updated_date: '2026-12-17T19:47:36Z'
labels:
  - teensypilot
  - clamp-stick-pulses
  - ready-for-agent
dependencies: []
references:
  - groma:teensypilot-pilot2-0-lib-flight-core-src-setpoint-09f9f608
documentation:
  - openspec/changes/archive/2026-12-17-clamp-stick-pulses/proposal.md
ordinal: 13000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
stickToRange clamps the pulse to STICK_MIN_US..STICK_MAX_US before the linear map, so no angle setpoint or yaw rate exceeds its configured limit. The characterisation test for a lost pulse flips from 135° to 45°. Spec: attitude-control (both requirements' new scenarios).
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Pulses above and below the stick range give the configured limit for pitch, roll and yaw, proven by host tests
- [x] #2 A lost pulse (0 µs) gives the maximum angle, not 135°: the characterisation test flips
- [x] #3 Inside the range nothing changes: the existing setpoint tests pass unchanged, and the native tests and bench build pass
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
stickToRange clamps the pulse to STICK_MIN_US..STICK_MAX_US before mapping; the lost-pulse test flips from 135° to 45°, and new tests cover pulses beyond the range for pitch/roll and yaw. 60 native tests pass; bench and flight build.
<!-- SECTION:FINAL_SUMMARY:END -->
