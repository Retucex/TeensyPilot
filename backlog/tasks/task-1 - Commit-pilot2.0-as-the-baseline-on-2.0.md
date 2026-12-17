---
id: TASK-1
title: Commit pilot2.0 as the baseline on 2.0
status: Done
assignee: []
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-12T01:12:55Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies: []
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 1000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
On TeensyPilot's local 2.0 branch, commit pilot2.0/ exactly as it is (and the deletion of Sketch1/FlightController.ino if it was ever tracked), so the refactor has a clean diff. No code changes.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 pilot2.0/ is committed unchanged on 2.0
- [x] #2 ~/.platformio/penv/bin/pio run -d pilot2.0 builds the existing teensy41 env
<!-- AC:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
Committed pilot2.0/ unchanged on TeensyPilot's 2.0 branch (04a579f, 7 files; .pio and IDE state excluded by its own .gitignore). Sketch1/FlightController.ino was never tracked, so there was no deletion to commit. pio run -d pilot2.0 builds teensy41 successfully.
<!-- SECTION:FINAL_SUMMARY:END -->
