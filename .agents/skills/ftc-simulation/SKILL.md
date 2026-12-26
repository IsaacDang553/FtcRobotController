---
name: ftc-simulation
description: Run paired offline FTC simulations of flywheel control or autonomous decisions.
---

Check the relevant study and cached results first. For a flywheel smoke test use `.\ftc.cmd simulate flywheel --seed 0` at the Git root. Reuse only matching dependencies, inputs, parameters and seeds. Rerun when provenance is uncertain. Use research/offline/control.py for the smoke case and v10312/routine.py for planning. Use identical seeds and uncertain alternate plants. Include stops, objective tradeoffs and assumptions. A smoke case cannot rank policies.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
