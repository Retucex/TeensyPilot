---
id: TASK-8
title: Send a valid ESC stop pulse instead of 0 µs
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:29:18Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-7
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 8000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Stop becomes the configured stop pulse (default 1000 µs) at power-up and whenever Disarmed. Flip the characterisation test first. Spec: motor-output 'Stop is a valid ESC stop pulse'.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Test for the stop value goes red then green
- [x] #2 flight build sends the stop pulse from setup()
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot cbf58cd: ESC_STOP_US = 1000 (test_config went red at 0, green at 1000). setup() writes stop right after attach: Servo's attach() defaults to 1500 µs, which the old code sent for over a second before its first write. 50 native tests pass; bench and flight build.
<!-- SECTION:FINAL_SUMMARY:END -->
