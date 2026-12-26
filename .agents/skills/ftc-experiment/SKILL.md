---
name: ftc-experiment
description: Design a new FTC experimental OpMode or review its logging contract.
---

From the Git root run `.\ftc.cmd context experiment`. Check the lab checklist, hardware register and protocol. Specify units, IDs, stop reasons, clock, censored trials, observations and zero-output cleanup. Require doubles, injected faults, parser round-trip and build. Keep unverified suites locked.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
