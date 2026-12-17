---
id: TASK-12
title: Share the telemetry frame encoding with BaseRadio
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:34:20Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-11
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 12000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Move TelemetryFrame's packed encoding into one header included by pilot2.0 and TeensyPilot.BaseRadio by relative path, with a size static_assert. Update BaseRadio's decode buffer to the shared size. If the Visual Micro toolchain is not available here, say so in the PR. Spec: telemetry-frame 'Controller and ground station share one encoding'.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Both sides include the same header and size check
- [x] #2 pilot2.0 builds; BaseRadio builds or the gap is stated
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot 0e2845a: shared/telemetry_frame.h (field list, packed TelemetryWire, TELEMETRY_WIRE_SIZE 120, static_assert) included by pilot2.0 (-I ../shared) and BaseRadio ("../shared/telemetry_frame.h"). BaseRadio checks len and prints the same columns. Visual Micro not available: compiled with PlatformIO for an Uno from the sketch folder instead; both ends fail on a wrong size. The PR body must state the Visual Micro gap.
<!-- SECTION:FINAL_SUMMARY:END -->
