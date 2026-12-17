---
id: TASK-10
title: Make the integral term time-scaled and clamped
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:30:54Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-6
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 10000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Replace the 10-sample sum with error x dt accumulation limited by the configured clamp. Flip the characterisation test first. Spec: attitude-control 'The integral term is independent of loop rate'.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Test: same error for 1 s gives the same integral at 100 Hz and 1000 Hz
- [x] #2 Test: integral stops at the clamp
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot ae44d08: AxisPid integrates error x dt, clamped to ±I_CLAMP (50 deg·s); I read before adding the step's error, so zero on the arm step. dt passed from step(); dt outside (0, 0.1) s adds nothing (plausibleStep, shared with heading hold). Tests: 100 Hz vs 1000 Hz same integral, clamp both ways, unwind; the old 10-sample tests failed against the new signature first. 52 native; bench and flight build.
<!-- SECTION:FINAL_SUMMARY:END -->
