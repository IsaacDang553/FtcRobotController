# Controller history

[Notebook](CURRENT_STATE.md) · [Equations](MATHEMATICAL_MODELS.md) · [Evidence](EXPERIMENTAL_FINDINGS.md)

Several strategies coexist. The home lab controls its own outputs. Changes here do
not automatically transfer to Blocks, autonomous code or other diagnostics.

| Evidence | Design question and result |
|---|---|
| [RPM hold history](../README_RPM_Hold_Fix.md), commit `9070869` touching RPM work | Historical velocity regulation and underspeed correction. Inspect [RPM](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/RPM.java) for the current wrapper. Do not infer the exact installed revision from a patch title. |
| [V7 stability lab](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelStabilityLab.java) and [V8 ID](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelIdentificationLab.java) | Separate stability observations from open-loop identification. Two aborted ID trials explain the difference between collected and completed trials. |
| [IdentifiedFlywheelPI](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/IdentifiedFlywheelPI.java) | Unloaded model-based PI up to 1800 RPM, 6.05 V and 50% duty bounds, proportional 0.0035 and integral 0.0010. The [learning roadmap](../LEARNING_ROADMAP.md) calls V8.3 validated at 1500 and 1800. That is a historical assessment. |
| [Headroom](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/CompetitionHeadroomPI.java), [target](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/CompetitionTargetPI.java), [recovery](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelRecoveryPI.java) | Separate experiments investigated voltage margin, higher targets and recovery. The archive contains 26 ModelPI files, 20 ending stable and six not stable across versions. Do not pool them as one controller. |
| [Adaptive feedforward](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/AdaptiveFeedforwardPI.java), [VoltageHoldPI](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/VoltageHoldPI.java), [ReadyShotController](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/ReadyShotController.java) | Fixed-per-trial learning and reconstructed voltage hold. VoltageHoldPI uses the historical affine feedforward with extra trim, 0.0035 proportional and 0.001 integral gain. Its integral zone is 150 RPM. |
| V10.3.5 and V10.3.6 | Recorded guard crossings motivated a more conservative stationary lab. Git history for HomeShotRoutine starts at `e983f73`. Exact intermediate binaries, gains and mechanical conditions cannot be reconstructed from these filenames alone. |
| [V10.3.7 notes](../START_HERE.txt) | Lab-only lower nominal voltage, altered PI, rapid raw-speed correction and high-speed ceiling. No observed crossings in seven files. Missing observations and early stops prevent declaring success. |
| [V10.3.8](../V10_3_8.md) | Preserve regulation while isolating timing and interaction effects. Controller file unchanged from `e983f73` to `ac6622b`. Changes to polling, cleanup and logging can still affect physical response. |

To compare the active controller revisions, run `git diff e983f73 ac6622b -- 'TeamCode/src/**/HomeLabVoltageController.java'`.
For wrapper behavior also inspect the routine, input, sequence and OpMode. A zero controller
diff does not imply identical loop timing.
