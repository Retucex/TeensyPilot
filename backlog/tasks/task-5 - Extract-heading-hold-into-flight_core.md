---
id: TASK-5
title: Extract heading hold into flight_core
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:25:52Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-4
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 5000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Replace the setpoint swap inside computePid with a heading-hold component: yaw stick sets a turn rate integrated into the heading setpoint, wrapped within a full circle. dt is computed once per loop in main.cpp and passed in. Characterisation tests pin today's behaviour.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Heading-hold tests pass in native, including wrap past 0/360
- [x] #2 bench builds and its output is unchanged
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 4060aa6: HeadingHold in lib/flight_core (reset, advance with the dt sanity window, short-way error); main.cpp passes dt in. test_heading_hold: 8 characterisation tests incl. wrap past 0/360 both ways (38 in native, all pass). Bench and flight build; the yaw float ops and the one fused op are unchanged, now inside HeadingHold.
<!-- SECTION:FINAL_SUMMARY:END -->
