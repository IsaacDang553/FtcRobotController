---
name: ftc-motion
description: Investigate FTC pose drift, coupled mecanum dynamics or route error.
---

From the Git root run `.\ftc.cmd context motion`. Trace FieldOdometry, pod signs, units and origin. Review v10311/coupled.py and v10312/results/design.csv. Separate reference, odometry and independent endpoint truth. Report session-level residuals and identifiability before proposing experiments.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
