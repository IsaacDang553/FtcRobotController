# Engineering decisions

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

For future entries include date, revision, evidence, alternatives, reason,
tradeoff, validation level and explicit condition for reconsideration.
