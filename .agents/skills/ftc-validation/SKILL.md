---
name: ftc-validation
description: Select regression checks for FTC changes and verify an Android build.
---

From the Git root run `.\ftc.cmd validate changed`. Use --base with the actual merge base for committed changes. For safety or release work run validate all. Inspect the first failed log and rerun fresh after fixes. Report test scope and skipped checks. A compiled APK cannot certify hardware.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
