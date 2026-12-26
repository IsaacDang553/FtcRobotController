# Offline engineering commands

At the Git root use `.\ftc.cmd` in PowerShell or `python -B tools/ftc.py` with the environment in [Contributing](../CONTRIBUTING.md). These tools never start ADB. The Windows collector is separate. Codex discovers [repository skills](../.agents/skills) from the working directory through the Git root. Invoke `$ftc-context` in a new session. Restart if discovery is stale. [OpenAI skill guide](https://developers.openai.com/codex/skills/)

| Command arguments | Meaning |
| --- | --- |
| `status --base HEAD` | Compact tracked and untracked delta. Set base to a verified merge base for committed work. |
| `context flywheel` or `context HomeShotRoutine` | Java paths relative to the teamcode package, approximate method lines, referenced classes, candidate callers and hardware expressions. Also accepts motion, simulation, resume, research, blocks, diagnostics, hardware, experiment or method text. |
| `analyze latest`, `diagnose latest`, `report` | Supply --archive PATH or FTC_ARCHIVE. Latest compatible Cal1038/1039 sample by manifest UTC, linked timing, raw ready error in RPM and stop status. Report saves private JSON. Inspect events and observations separately. |
| `compare V10.3.8 V10.3.9` | Per-session records on the frozen snapshot only. Count failures. No inference of improved shot success. |
| `simulate flywheel --seed 3` | One 15 s synthetic smoke scenario, 65 ms interval, plant gain ×0.96 and lag ×1.08. Reports tracking RMSE from seven seconds. No actual robot commands. |
| `validate changed --base HEAD` | Navigation and metadata for documentation-only diffs. Other or empty diffs trigger full checks and assembly. Use validate all for controller and release review. |
| `build --offline`, `release prepare --offline` | Current debug build or tested tagged diagnostic package under dist. Omit --offline for uncached Gradle dependencies. No installation. |

## Context and trust

Use the [decision log](../FTC_Robot_Project/FTCRobotController/research/DECISION_LOG.md), [version map](../CHANGELOG.md), [data register](DATA.md), [model registry](../FTC_Robot_Project/FTCRobotController/research/studio/registry.json) and [open issues](../ROADMAP.md) for exact evidence. Check hardware names against the actual configuration with a local operator. No saved profile can establish the installed motor. Request model, reduction, transmission, encoder, wiring and builder approval before replacement work.

Start with one compact query and inspect only relevant source, affected tests and error logs. A regex index may miss overloads, dynamic names or indirect calls. Read the actual code for safety decisions. After interrupted work retain revision, evidence, failures and next action in the lab checklist.

SQLite, JSON and logs live in ignored .ftc-local. A source stat change or class inventory change refreshes Java entries. Use --fresh after timestamp-preserving copies. The analysis rehashes the archive and validates selected CSV bytes on first contact with a new container. The cache includes metadata, implementation, runtime, model and hardware documentation. Unverified exports stay unclassified. For full inventory checks use tools/check.py --archive PATH. Simulation keys also include the Git revision, working Java, offline Python, seed, plant and dependency versions. Successful checks and builds always run fresh. --fresh discards disposable cached values. Keep local cache and logs private.

On failure inspect the named log, resolve the missing dependency or ambiguous revision and repeat. Never edit measurements to satisfy a check. Rehearse the cache tests with `python -B tools/test_tools.py`. Avoid parallel writers. Review the diff before committing any generated report.


[Validation evidence and measured costs](REVIEW.md)
