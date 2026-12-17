---
id: TASK-4
title: Extract the per-axis PID into flight_core
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:24:42Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-3
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 4000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Move the PID into a small PID-axis class configured per axis from config.h. Characterisation tests pin today's output, including the 10-sample 'integral' and the gyro-rate D term.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 PID characterisation tests pass in native
- [x] #2 bench builds and its output is unchanged
<!-- AC:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
2026-12-14: AC #2 ticked from a host differential (old computePid vs AxisPid, 5M random loops with arm resets and the yaw path: 0 mismatches) and the same Teensy float op sequence (no new fused ops); no board connected. Confirm with a bench run on the board, with TASK-3's.

2026-12-14: owner: no hardware check needed; these slices test the factory.
<!-- SECTION:NOTES:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 3074c0f: AxisPid in lib/flight_core (one per axis, gains from config.h, 10-sample history, reset() on the arm edge); setpoints stay in main.cpp. test_pid: 8 characterisation tests (30 in native), all pass. Bench and flight build. Slot counter is per instance instead of loopIndex: unobservable, since after a reset the sum is the last <=10 errors either way.
<!-- SECTION:FINAL_SUMMARY:END -->
