# FTC research notebook | 2026-12-13

**Physical work and unified lab development remain paused.** The transfer has changed. Its replacement profile is unverified. No powered use or calibration carryover.

**Engineering handoff.** [Local tools](../../../docs/TOOLS.md) and [checks](../../../docs/REVIEW.md) are available. Use `ftc.cmd context resume` at the Git root. Keep the engineering branch private. This review branch and the four historical milestone tags are public. Keep private data and development history separate. Further publication and releases require approval.

Start with the
[master checklist and exact handoff](laboratory/CHECKLIST.md). The new laboratory
is incomplete. A subsequent isolated debug build of 936d2e6 passed. No deployment or physical authorization.

**Last accepted research** is [V10.3.12 robust estimation and autonomous planning](v10312/README.md).
See the [dashboard](v10312/Dashboard.html), [diagnostic proposal](v10312/SHADOW.md)
and [previous numerical study](v10311/README.md).
Physical characterization is paused.
V10.3.9 at c63ab0e remains the physical reference. Transfer optimization is deferred.

| Topic | Start here |
|---|---|
| Hardware | [Configuration register, frozen Core Hex archive and provisional HD Hex transfer](HARDWARE_CHARACTERIZATION.md) |
| System | [Architecture](ARCHITECTURE.md) · [Roadmap](ROADMAP.md) |
| Evidence | [Experimental findings](EXPERIMENTAL_FINDINGS.md) · [Archive audit](audit.py) |
| Theory | [Mathematical models](MATHEMATICAL_MODELS.md) · [Controller history](CONTROLLER_HISTORY.md) |
| Practice | [Testing protocol](TESTING_PROTOCOL.md) · [Decision log](DECISION_LOG.md) · [Lessons](LESSONS_LEARNED.md) |
| Next questions | [Future research](FUTURE_RESEARCH.md) · [Course plan](COURSE_PLAN.md) |

## Status by evidence level

- **Installed** — [V10.3.9 timing revision](V10_3_9.md) from `c63ab0e` passed
  installation digest and runtime registration checks. Two archived sessions now support timing review. No general field acceptance.
  Establish an unloaded timing baseline first, then characterize loaded behavior
  with linked observations before evaluating predictive recovery.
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

Core Hex is historical only. Confirm the motor, gearing, encoder and wiring with the builder.
Two V10.3.9 sessions have been [replayed](offline/README.md). A direct-drive HD Hex remains a hypothesis. No powered replacement test implementation or use until
mechanical confirmation. Existing feed commands and approvals cannot carry over.

1. Before physical operation, review stop latency and observation retention against the code.
   A cap is checked in software. A blocked call can delay the actual zero command.
2. For separately authorized supervised testing, start unloaded. Check shutdown timing, voltage, currents, standstill,
   cooldown confirmation and complete exports. Preserve aborted runs alongside successes.
3. Only after review, collect linked transfer and observed outcome data. Separate unmarked
   attempts from misses. Establish reproducible single outcomes before three-ball claims.
4. Recover the retrospective model-fitting script and split. The retrospective replay (104.906 versus 104.761 RPM) disagrees
   with the reported improvement. Keep the controller unchanged pending better evidence.

For every update add the date, source revision, archive hash, observed results, validation
level, counterexamples and remaining questions. Keep private backups outside the repository.
