---
name: ftc-context
description: Resume FTC work, locate a Java symbol or recover a paused handoff.
---

From the Git root use `.\ftc.cmd status` for revision state or `.\ftc.cmd context CLASS` for a symbol. For interrupted work use `context resume` and the current handoff. Expand only unresolved dependencies. Check the cited lines and relevant diff before stating current behavior. End with revision, evidence, next gate and blockers.

Use [command scope and failure handling](../../../docs/TOOLS.md) as needed. Report gaps if inputs are missing.
