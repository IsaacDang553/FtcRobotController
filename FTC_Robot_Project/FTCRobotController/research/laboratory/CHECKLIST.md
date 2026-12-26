# Coordinated laboratory checklist

> **Later review.** The team reports changed transfer hardware. No powered use or carryover of historical calibration. The 936d2e6 Android build passed in isolation. The unified lab remains incomplete. Two V10.3.9 sessions were subsequently archived and replayed. Earlier status statements below describe their original checkpoint.

## PAUSED • 2026-12-13 • supersedes initial statuses below

User explicitly paused all branches. Resume only on explicit request. Local checkpoint
subject “Pause unified lab development and preserve partial research branches”.
Initial checklist f2e0aad. Accepted research 86475dc, physical V10.3.9 c63ab0e.
No deployment, activation, Android build or new physical validation this phase.
No review APK yet. Leave unrelated historical untracked files in place.

### Saved work and blockers

- 3–6. [Parallel numerical work](../v10315/README.md) includes a frozen protocol,
  identification, comparisons and outputs. The branch reported 864 simulated runs,
  damped split 15.372 vs PI 18.570 RPM and 11.678 vs 13.049 V variation.
  Robust refit worsened session CV. No coefficient changes. Documentation interrupted.
  Do not repeat completed research. Retain V10.3.12 negative findings on attribution,
  conditioning and quantization-aware prediction.
- 7–16. Four draft classes under TeamCode/src/main/java/org/firstinspires/ftc/teamcode/lab.
  LabPlan contains local Y then held RB gate, A unloaded 12 s PI, B 16 directional
  presets, C eight design points from v10312/results/design.csv, D preview and E locked.
  ShadowBank runs plant, single and split estimates on identical inputs. LabRecord
  buffers UL1 rows. LabRunner implements trial logic, stop checks and settling.
  No hardware adapter or registered TeleOp exists. None compiled or tested. A–C
  availability in code is provisional, not authorization. D has names only.
- 17–19,25–27. research/studio contains partial SQLite schema, registry, analysis,
  Python sidecar and launchers. Integration, HTML dependencies, incremental import,
  fault handling and integrity remain unverified. Existing Documents/FTC-Lab remains
  canonical. Keep local DB, private archives and generated caches out of Git.
- 20–24,31. research/virtual contains localization, navigation, scene, HTML and
  generated outputs. Branch reported four coupled-session analyses. Review incomplete
  documentation, playback, collision and ground-truth limitations before claiming readiness.
- 28–30,32–41. Still need regression harness, build evidence, APK identity, recovery
  instructions, safety review, operator guide and final acceptance report.

### Exact continuation order after explicit resumption

1. Read AGENTS.md, TESTING_PROTOCOL.md, v10312/SHADOW.md and the four Java drafts.
   Full master brief is the user attachment under .codex/attachments/9f3f7236-b9e7-47c3-9f6c-6007763a3f96/Pasted text.txt.
   Prioritize the laboratory, not a separate research release.
2. Implement LabRunner.Port in the advanced package for HomeCycle access, with
   FieldOdometry/Pinpoint bridge in teamcode. Reuse HomeShotRoutine setup safeguards,
   electrical and timing gates, fresh bulk samples, mode/alias checks, measured
   standstill, confirmed cooldown, guard before each write and independent finally
   zeroing/restoration. Keep HomeLabVoltageController exclusive, no transfer or intake.
   Check timeout versus fault precedence, post-cut settling, clock and log completeness.
3. Add one local Diagnostics TeleOp. Require fresh setup, clearance and per-trial
   authorization. Lock faults. Review B/C bounds before enabling movement. Implement
   D references and simulation checks separately. Keep E and replacement transfer off.
4. Match LabRecord UL1 UnifiedLab-UUID.csv with Studio, supply source commit identity,
   join the verified FTC-Analysis.zip workflow without changing canonical measurements.
   Finish missing sidecar assets and tests. Check interrupted branches before reuse.
5. Add Java/Python parity, SDK doubles, scheduler, emergency abort, logging and fault
   tests using validation/home_reliability.py as precedent. Run existing regressions,
   then offline :TeamCode:assembleDebug with Android Studio JBR. Verify scope, APK hash,
   signing, Blocks and registration evidence. Prepare operator, backup and rollback
   instructions. No push, deployment or physical testing without separate approval.

Starting point 86475dc includes the complete V10.3.12 study, designs, simulator and diagnostic specification. Robot baseline c63ab0e. Preserve d194504, 7e04838, 82b76cb, all live data and historical code. No deployment or physical trials in this work.

| Assignment | Baseline and completion gate | Initial state |
|---|---|---|
| 1–2 preservation | Inspect Git, source paths, archive and Lab Sync | Inspected |
| 3–6 estimation | Reuse V10.3.12, Java parity and further robust comparisons | In progress |
| 7–9 motion | Preserve FieldOdometry, use held-out fits and D-optimal design | In progress |
| 10–16 laboratory | One TeleOp, bounded plans A–D, E locked, explicit local gates and abort | In progress |
| 17–19 evidence | Buffered CSV, verified sync, SQLite, analysis and hardware separation | In progress |
| 20–24 twin | Reuse prior dynamics, extend virtual playback and design | In progress |
| 25–26 Studio | Local index and reports, no remote control | In progress |
| 27–30 delivery | Configuration, Java/SDK tests, review APK, rollback and recovery | Pending verification |
| 31 measurement | Future clock and ground truth integration | Design only |
| 32–34 knowledge | Derivations, negative results, evidence and learning index | In progress |
| 35–36 safety | Review physical setup and validation order separately | No physical approval |
| 37–41 handoff | Document validation, dependencies and exact continuation | Pending |
