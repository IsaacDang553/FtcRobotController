# Engineering decisions

## 2026-12-13 • V10.3.12

Keep the damped observer experimental. Its simulated tracking benefit does not
establish reliable load attribution. Retain multiple coupling hypotheses. Select
trajectory references according to the objective. The [shadow design](v10312/SHADOW.md)
has no command authority and has not been integrated.

## 2026-12-13 • V10.3.11 remains computational

Keep the damped two-timescale observer as a simulation candidate. In [fresh simulated
comparisons](v10311/results/confirm.csv) the advantage was concentrated in sustained loads.
Retain physical PI. Do not infer a load event from the estimated offset alone.

## 2026-12-13 • Keep offline policies isolated

Retain V10.3.9. The [paired study](offline/README.md) shows modest improvement from
bias correction at increased command variation. Prioritize estimator calibration and
jitter replay. No change to controller parameters, limits or physical test status.

[Notebook](CURRENT_STATE.md) · [Controller evidence](CONTROLLER_HISTORY.md)

| Evidence or date | Decision and rationale | Revisit when |
|---|---|---|
| V7 source | Use directional motion estimates and bounded coast fits. Fitting separate directions accommodates asymmetric observations. | Independent endpoints cover more directions and surfaces. |
| V9.7.1 guide | Preserve pose across repeated compatible initialization. Reset only against known ground truth. Two rapid logs show double-initialization aborts. | Pose ownership or localization source changes. |
| `e983f73` | Preserve V10.3.7 as local baseline, including uncommitted model and validation work. | Keep the commit and verified backup as historical evidence. |
| `ac6622b` | Hold gains fixed while separating watchdog, deadline and operator paths. Stored observations and measured timing address ambiguity without changing the experiment's electrical envelope. | Review real V10.3.8 timing and observed outcomes. |
| 2026-12-12 | Require operator confirmation and sampled standstill. A thermal wait cannot be inferred from speed. | Independent temperature data and team-approved criteria exist. |
| 2026-12-12 | Buffer powered-loop records in RAM. This reduces blocking I/O but risks loss on process failure. | Measure lost records or latency before considering bounded asynchronous logging. |
| 2026-12-12 | Retain both supplied plant fits and separate coast artifact. Matched replay did not establish the claimed improvement. | Original fitting protocol and independent holdouts are available. |

## Approved deployment, 2026-12-12

Tracked working tree and index matched `ac6622b451a0a95eaeac72d1e910aaedac2b70bb`.
No untracked files under either active module's src. The new notebook and historical
untracked copies were excluded by building from an isolated Git archive.
The V10.3.7 parent bundle verified as `e983f734da093f853aeb1c8c183ad4e86e546bf0`.
The previous installed APK had the V10.3.7 Diagnostics annotation. Its exact source
commit cannot be inferred from that label alone.

- Local private folder `%USERPROFILE%\Documents\FTC-Deployment-ac6622b` contains
  `pre-install.apk`, source export, build log, installed APK and registration lines.
- Rollback APK SHA-256 `dac5589b16d68f4c2cf6b60bb7c23e7696e7dc601962056d6fec3de967bbec46`.
- Installed APK SHA-256 `483c07a5bd89c2282aa8b2f699f658203d6c0341b758299cf9f642c138aa0cc1`,
  verified by pulling the installed package. Both APKs have matching signing
  certificates and SDK package `com.qualcomm.ftcrobotcontroller` 12.0, code 63.
- Runtime log at Hub time 17:53:36.936 registered HomeShotLab as
  `V10.3.8 - Three Ball Reliability`. The subsequent logged switch was
  `$Stop$Robot$`. No remote OpMode activation or physical trial. A rollback
  requires separate approval.

## Wireless Lab Sync, 2026-12-12

Use the hardware serial across transports. Keep the PC-side tools outside robot
source. A fresh wireless pull matched all 378 original SHA-256 digests with USB
absent. A deliberate PC ADB drop recovered automatically with zero duplicates.
The live launcher also passed after adding retries for an observed transient
disconnect. A current-process idle marker was observed. Mode transitions and
same-name updates were tested synthetically only. No robot code or app changed.
Keep the pre-wireless backup and frozen research ZIP as provenance. The live
analysis ZIP includes revised tools and therefore has a different file hash.

## V10.3.9 timing revision, 2026-12-12

The [575-row baseline](V10_3_9.md) shows one stale write despite no recorded
overspeed. Isolate scheduling and measurement effects. Keep controller and
watchdogs unchanged. Use a checked snapshot per module instead of reducing
current measurement frequency. Prefer pacing over a constant delay, use measured
write latency to schedule transfer OFF earlier, and distinguish session-only marks.
Reassess after independent Hub measurements. No deployment authorized for this build.

## Approved V10.3.9 installation, 2026-12-12

Built the isolated Git export of `c63ab0e21ad82cac1cb2f5a34a097f0ccf0c83c5` offline.
All 382 source export entries matched after building. The prior development build
differed in generated build timestamps. The installed APK pulled over wireless ADB
matched the isolated build SHA-256
`34d292bdd9f878f9cce8623033f13625ee640943bfc070d2bda795e1bd6e2fb3`.
The pre-install APK matched the previously verified V10.3.8 digest. Keep
`%USERPROFILE%\Documents\FTC-Deployment-c63ab0e\rollback-V10.3.8.apk` and
`history.bundle` for recovery. Hub log time 19:59:45.873 confirmed registration
of HomeShotLab as V10.3.9 - Three Ball Timing. No remote OpMode activation.
Physical validation is pending. No approval for further installations is implied.

## Transfer hardware boundary, 2026-12-12

Preserved the 414-entry pre-replacement collection under a [separate hardware
record](HARDWARE_CHARACTERIZATION.md). Bare HD Hex direct drive is provisional.
Reduced torque and coarser displacement feedback make time scaling unreliable.
Defer intensive Core Hex tuning and any powered replacement implementation.
Require builder confirmation, independent characterization and fresh approvals.

For future entries include date, revision, evidence, alternatives, reason,
tradeoff, validation level and explicit condition for reconsideration.

## Repository review after 936d2e6

The team reports a replacement transfer. Require a new profile and explicit approval. The physical baseline remains historical. Preserve the V10.3.9 controller unchanged. Isolated builds passed for c63ab0e and 936d2e6. Compilation does not close the lab validation checklist. The [review map](../../../CHANGELOG.md) separates original commits from publishable snapshots. [Reproduction notes](../../../docs/DATA.md) identify the frozen archive. The strict replay reproduced 48.569 RPM. No new physical evidence or permission to deploy.
