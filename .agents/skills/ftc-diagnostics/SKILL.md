---
name: ftc-diagnostics
description: Investigate a recorded FTC watchdog, stop, telemetry gap or electrical fault.
---

From the Git root run `.\ftc.cmd diagnose latest`. Inspect linked timing rows, events, shutdown and operator journals by exact session. Separate command return from actual motion. Check timing phases, current, invalid samples and sensor age before gain suggestions. Preserve ambiguous outcomes. No fault restart.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
