---
id: TASK-9
title: Keep fractions of a degree in stick-to-setpoint mapping
status: Done
assignee:
  - '@claude'
created_date: '2026-12-12T00:39:24Z'
updated_date: '2026-12-14T19:29:58Z'
labels:
  - teensypilot
  - pilot2-flight-core
  - ready-for-agent
dependencies:
  - TASK-6
documentation:
  - openspec/changes/archive/2026-12-14-pilot2-flight-core/proposal.md
ordinal: 9000
---

## Description

<!-- SECTION:DESCRIPTION:BEGIN -->
Replace integer map() with float mapping. Flip the truncation characterisation test first. Spec: attitude-control 'Pitch and roll sticks set angle setpoints without truncation'.
<!-- SECTION:DESCRIPTION:END -->

## Acceptance Criteria
<!-- AC:BEGIN -->
- [x] #1 Test: a 0.4° deflection gives a 0.4° setpoint
<!-- AC:END -->

## Implementation Notes

<!-- SECTION:NOTES:BEGIN -->
2026-12-11: the attitude-control requirement title ('without truncation') and proposal story 6 say map() truncates; it rounds. Fix that wording in the change as part of this task.
<!-- SECTION:NOTES:END -->

## Comments

<!-- COMMENTS:BEGIN -->
author: Claude
created: 2026-12-12T01:24:31Z

---

Found in TASK-3: Teensy 4's integer map() rounds to the nearest whole degree rather than truncating (1505 µs -> 0°, 1506 µs -> -1°), and a lost pulse (0 µs) extrapolates to 135°. test_setpoint pins both; this fix should flip the rounding cases.

---
<!-- COMMENTS:END -->

## Final Summary

<!-- SECTION:FINAL_SUMMARY:BEGIN -->
TeensyPilot cd182b2: float linear mapping replaces the integer map() for pitch/roll and yaw rate. Stick input is whole µs (0.09° a step), so the test uses 1496 µs -> 0.36° and 1505 -> -0.45° instead of exactly 0.4°; both failed before, pass now. Yaw rate also keeps fractions (beyond the spec's pitch/roll scenario, within the task's 'replace map()'). 50 native tests; bench and flight build.
<!-- SECTION:FINAL_SUMMARY:END -->
