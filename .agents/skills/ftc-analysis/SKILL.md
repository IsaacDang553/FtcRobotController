---
name: ftc-analysis
description: Analyze a private FTC export or compare previously recorded flywheel versions.
---

From the Git root run `.\ftc.cmd analyze latest`. Use FTC_ARCHIVE and docs/DATA.md. Reuse the incremental index for unchanged recordings. For the frozen snapshot use `compare V10.3.8 V10.3.9`. Investigate flagged sessions locally and return aggregates with units. Check sample and timing linkage, duplicate revisions, exposure time and missing observations. Report per-session counts and archive digest. Never pool replacement data with Core Hex.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
