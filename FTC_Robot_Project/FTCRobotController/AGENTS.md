# FTC research engineering

Follow the [root workflow](../../AGENTS.md). Transfer hardware changed. No carryover of historical calibration. Consult relevant sections of [current evidence and index](research/CURRENT_STATE.md) and [test protocol](research/TESTING_PROTOCOL.md).
The Gradle project here is nested below the Git root. Use TeamCode/src/main/java,
never the archived TeamCode/TeamCode copy. Older replacement instructions are historical.

- Inspect the relevant diff, code and configuration. For empirical claims check the source trials locally. Keep
  working revisions recoverable. Preserve failures, measurements, and historical programs.
  Do not deploy, push, delete history, reorganize active source or hide diagnostics without approval.
- Separate measured data, simulation, mathematical prediction, and proposals. Document
  units, inputs, assumptions, alternatives, error metrics, held-out evidence and uncertainties.
  Diagnose timing, instrumentation and operator effects before proposing gain changes.
- Preserve all safety gates. No increases without validation and explicit approval.
  Require measured standstill and operator-confirmed cooldown. Motion cannot verify temperature.
  Never automatically restart a faulted session.
- Keep Blocks and operator controls simple. Preserve CSV compatibility and identifiers.
  Keep raw files, credentials, build products and private backups outside new commits.
- For a revision, run relevant unit and fault tests and SDK build before seeking deployment
  approval. Record commands, outcomes and gaps. Update applicable research pages, decision log,
  version history and next experiment. Keep synthetic data out of the live lab archive.
