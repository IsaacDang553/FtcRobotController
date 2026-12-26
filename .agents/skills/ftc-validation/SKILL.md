---
name: ftc-validation
description: Select regression checks for FTC changes and verify an Android build.
---

Inspect the affected paths first. For documentation alone run `python -B tools/docs.py` in the project environment. For code use `.\ftc.cmd validate changed` at the Git root with --base set to the actual comparison commit. Significant controller changes, safety changes and releases require `validate all`. Inspect the first failed log and rerun fresh after fixes. Report test scope and skipped checks. A compiled APK cannot certify hardware.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
