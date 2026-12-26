# Experimental data and reproducibility

| Storage | Contents |
| --- | --- |
| Git | Scripts, protocols, selected derived metrics, session identifiers, plots and synthetic examples after review. Research dashboards can embed data. Review rendered and source contents. |
| Release assets | Reviewed source packages, debug build, release notes and hashes. Experimental data requires separate explicit consent and de-identification. |
| Private external storage | Original CSVs, revisions, raw exports, deployment backups, network identities, database, team notes and course submissions. Maintain verified encrypted off-device copies. |

[Windows sync](../tools/lab-sync) stores raw revisions outside Android Studio. Treat monitored stop signals as hints. Preserve original bytes, failure rows, late marks and session context. Keep one immutable manifest per snapshot. A SHA-256 match verifies identity, not permission to publish. Never merge simulation output into live collection.

## Replay an authorized snapshot

Request the exact archive privately from the team. The Core Hex snapshot `FTC-CoreHex-31552803.zip` has SHA-256 `31552803c9225b5401cce58d153337552df34309b9c8f5a28197f25f468cf27e`. The loader checks 414 manifest entries including 396 CSVs and 25,915 records. Do not count embedded exports twice. The [V10.3.8 timing study](../FTC_Robot_Project/FTCRobotController/research/V10_3_9.md) requires a different ZIP.

After [setup](../CONTRIBUTING.md), point FTC_ARCHIVE at the private Core Hex ZIP and run from the Git root:

~~~powershell
$python = (Resolve-Path .\.venv\Scripts\python.exe).Path
& $python -B tools/check.py --archive "$env:FTC_ARCHIVE"
~~~

This check writes its session ledger to a temporary directory. The full studies replace derived tables. In a disposable clone install `FTC_Robot_Project/FTCRobotController/research/offline/requirements.txt` with pip and run `& $python -B run.py "$env:FTC_ARCHIVE"` separately from [offline](../FTC_Robot_Project/FTCRobotController/research/offline), [v10311](../FTC_Robot_Project/FTCRobotController/research/v10311) and [v10312](../FTC_Robot_Project/FTCRobotController/research/v10312) in order. Read each protocol before running. Without data, CI checks synthetic identification and controller behavior only.

## Interpreting the result

Use recorded prior duty times battery voltage and actual sample intervals. Start at measured RPM. The strict comparison stops before the first transfer or at eight seconds and drops the terminal row when no transfer occurs. Require 20 samples and peak ≥2100 RPM. Seven V10.3.7/8 sessions provided 432 training rows. Two V10.3.9 sessions supplied 222 replay rows. The first point in each run has zero error by construction. Compare [pooled errors](../FTC_Robot_Project/FTCRobotController/research/offline/results/models.csv) with [alignment sensitivity](../FTC_Robot_Project/FTCRobotController/research/offline/results/sensitivity.csv).

The retrospective coefficients yield 104.906 RPM, leaving the earlier 104.761 claim unresolved. Keep the original model alongside alternatives. Do not promote an observer on simulated score alone. Model mismatch and actual loads can look similar. New physical confirmation requires a locked model and new sessions.
