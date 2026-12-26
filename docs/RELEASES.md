# V10.3.9 • Three Ball Timing

**Stationary diagnostic reference.** Commit `ba31df9` on the review line preserves the TeamCode tree of `c63ab0e`. The original installation record and the fresh debug build have distinct hashes. The V10.3.8 rollback source is `team-v10.3.8`. Neither the paused lab nor the simulated controllers belong in the V10.3.9 package.

- [Operator protocol](../FTC_Robot_Project/FTCRobotController/research/TESTING_PROTOCOL.md) · [Timing changes](../FTC_Robot_Project/FTCRobotController/research/V10_3_9.md) · [Hardware](../FTC_Robot_Project/FTCRobotController/research/HARDWARE_CHARACTERIZATION.md)
- FTC SDK 12.0.0, Android package `com.qualcomm.ftcrobotcontroller`, version 12.0 (63), compile API 34, min 24, target 28. **Hardware hold.** The transfer has changed since these trials. Do not operate this build on the changed assembly. Confirm Driver Station compatibility and wiring independently. Never reuse these feed settings on the proposed HD Hex transfer.
- The reference includes loop pacing, bulk feedback, current and watchdog checks, transfer timing and linked operator observations. Blocking calls may delay a stop. No guaranteed physical cutoff latency.

## Download and review

Once approved and published, open the team fork's Releases and select **team-v10.3.9**. Until then use the reviewed local assets. Verify SHA256SUMS using `Get-FileHash -Algorithm SHA256`. TeamCode ZIP contains module sources, build inputs and notices. Use a fresh checkout of the matching full project for Android Studio. Never extract over working code. The APK is a debug build using the SDK's shared debug key. A matching signature alone cannot prove provenance.

## Prepare and roll back

From the review root use `python tools/release.py` with the annotated team tag available locally, Git, Java and Android SDK configured. Use `--offline` with populated caches. The script exports a clean tree and never deploys. Review checksums, test evidence and asset contents before creating a GitHub release manually. CI artifacts are temporary developer builds.

Before any separately approved installation preserve the previous APK, source, signing digest, robot configuration and logs. Confirm application ID, certificate, SDK compatibility and exact SHA-256. A designated operator can use Android Studio with the reviewed full checkout under local supervision. Check the installed digest and Diagnostics registration before considering an independently approved test. Stop on mismatch. To roll back, use the preserved V10.3.8 APK and [recorded digest](../FTC_Robot_Project/FTCRobotController/research/DECISION_LOG.md), repeat identity checks and verify Three Ball Reliability. Avoid clearing app data or bypassing signature checks.
