---
id: TASK-11
title: Generate serial log columns from the frame's field list
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:32:20Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-7
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 11000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Print the serial CSV header and rows from one field list shared with TelemetryFrame, so motors appear in frame order (fl, fr, bl, br). Spec: telemetry-frame 'Serial log columns follow the frame'.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Test or check: header motor order matches the frame
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 6520b4f: TELEMETRY_FIELDS X-macro (name, decimals, value from TelemetryFrame f) in flight_core; log header and rows generated from it, motors fl, fr, bl, br. Columns renamed and body rates added. test_telemetry_fields (4 tests, 56 native). The list is shaped so TASK-12 can move it to the shared header: BaseRadio expands it ignoring the value argument.
<!-- SECTION:FINAL_SUMMARY:END -->
