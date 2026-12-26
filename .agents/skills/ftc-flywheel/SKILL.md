---
name: ftc-flywheel
description: Investigate FTC flywheel PI, speed prediction or observer tuning.
---

From the Git root run `.\ftc.cmd context flywheel`. Compare HomeLabVoltageController with offline/spin.py and v10312/README.md. Distinguish coefficient fits from commanded volts. Compare per-run residuals against PI or historical prediction as applicable. Preserve failed attribution, saturation, quantization and prior holdout exposure.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
