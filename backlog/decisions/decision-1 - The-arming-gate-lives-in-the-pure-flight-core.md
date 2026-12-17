---
id: decision-1
title: 'The arming gate lives in the pure flight core'
date: '2026-12-12T00:33:58Z'
status: accepted
---
## Context

<!-- SECTION:CONTEXT:BEGIN -->
The rule 'when Disarmed, every motor command is stop' was applied in the ESC driver (writeMotors), a hardware shim with no tests. Telemetry showed the ungated mix. Agreed while grilling the pilot2.0 controller refactor on 2026-12-11.
<!-- SECTION:CONTEXT:END -->

## Decision

<!-- SECTION:DECISION:BEGIN -->
The arming gate lives inside the hardware-independent flight core, so the most safety-critical rule runs under host-side unit tests. The core produces two motor-related outputs: the mix (what the controller would send) and the motor commands (what it actually sends after the armed check). The telemetry frame carries both, so tuning data stays useful while the craft is disarmed on the bench.
<!-- SECTION:DECISION:END -->

## Consequences

<!-- SECTION:CONSEQUENCES:BEGIN -->
Telemetry content changes: it gains the motor commands next to the mix. This lands as its own commit straight after the behaviour-preserving extraction. A new output path cannot forget the gate.
<!-- SECTION:CONSEQUENCES:END -->

## Alternatives

<!-- SECTION:ALTERNATIVES:BEGIN -->
Gate in the ESC driver (the old behaviour): simple, but untested, and every new output path has to repeat it. Gate in the core with telemetry showing only motor commands: every disarmed bench log would read all-stop and hide what the controller was doing.
<!-- SECTION:ALTERNATIVES:END -->

