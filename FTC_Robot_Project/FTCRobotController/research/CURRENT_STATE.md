# FTC research notebook | 2026-12-12

**Current question:** Can the stationary lab reliably distinguish power regulation, delayed
I/O, transfer completion and actual ball exits across three balls? The immediate deliverable
is trustworthy evidence of each outcome. Integration with moving autonomous routines comes later.

| Topic | Start here |
|---|---|
| System | [Architecture](ARCHITECTURE.md) · [Roadmap](ROADMAP.md) |
| Evidence | [Experimental findings](EXPERIMENTAL_FINDINGS.md) · [Archive audit](audit.py) |
| Theory | [Mathematical models](MATHEMATICAL_MODELS.md) · [Controller history](CONTROLLER_HISTORY.md) |
| Practice | [Testing protocol](TESTING_PROTOCOL.md) · [Decision log](DECISION_LOG.md) · [Lessons](LESSONS_LEARNED.md) |
| Next questions | [Future research](FUTURE_RESEARCH.md) · [Course plan](COURSE_PLAN.md) |

## Status by evidence level

- **Pending deployment** — [V10.3.9 timing revision](V10_3_9.md) has passed desktop
  checks and Android debug compilation. Hardware performance and actual deadline
  accuracy are unmeasured. V10.3.8 is the most recently verified installation.
- **Source** — `e983f73` preserves V10.3.7. `ac6622b` on `codex/v10.3.8-reliability`
  adds timed acquisition, separate stop reasons, persisted approved cap and late observations.
  [Release notes](../V10_3_8.md) describe the implemented controls. [START_HERE.txt](../START_HERE.txt)
  describes the previous patch. Neither a higher-numbered file nor a historical install guide
  establishes the active or installed version.
- **Software validation from the V10.3.8 development run** — Android debug assemble passed,
  65,691 assertions passed, 108 simulated plant cases reached readiness, 44 synthetic CSVs
  parsed. See [test sources and scope](TESTING_PROTOCOL.md). These results predate the notebook.
- **Approved installation** — [deployment record](DECISION_LOG.md) confirms the isolated
  build from ac6622b matched the installed APK and HomeShotLab registered. No OpMode was
  started remotely. USB-free Android Studio detection was subsequently verified twice.
- **Archived measurements** — the original recovery ends at V10.3.7. The subsequent
  [V10.3.8 snapshot](V10_3_9.md) contains four sessions, nine operator-confirmed
  exits, one COMPLETE and one stale write. No independently timed ball sensor
  evidence, validated thermal model or live wiring audit.
- **Proposed** — V10.4 follow-up code exists. The integrated moving study remains open.
  V11–V18 describe research questions, with some building blocks already present.

## Priority order

1. Before physical operation, review stop latency and observation retention against the code.
   A cap is checked in software. A blocked call can delay the actual zero command.
2. For separately authorized supervised testing, start unloaded. Check shutdown timing, voltage, currents, standstill,
   cooldown confirmation and complete exports. Preserve aborted runs alongside successes.
3. Only after review, collect linked transfer and observed outcome data. Separate unmarked
   attempts from misses. Establish reproducible single outcomes before three-ball claims.
4. Recover the retrospective model-fitting script and split. The current replay disagrees
   with the reported improvement. Keep the controller unchanged pending better evidence.

For every update add the date, source revision, archive hash, observed results, validation
level, counterexamples and remaining questions. Keep private backups outside the repository.
