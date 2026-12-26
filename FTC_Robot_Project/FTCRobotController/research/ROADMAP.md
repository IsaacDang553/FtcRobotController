# Roadmap and historical evidence

**V10.3.12** — [Research results](v10312/README.md) prioritize independent tests
of onset versus release damping and calibration of predictive uncertainty.
The [future validation design](v10312/SHADOW.md) is pending separate approval.

**V10.3.11** — [Offline results and follow-ups](v10311/README.md) prioritize blinded
load shapes, quantized estimators and feedback reserve under coupled-motion uncertainty.
Physical tests remain paused.

**2026-12-13 priority** — [Offline research](offline/README.md) takes precedence
over physical follow-ups below. Next compare observer coverage under logged jitter
and quantify coupled-motion error. Defer replacement transfer development.

[Notebook](CURRENT_STATE.md) · [Controller lineage](CONTROLLER_HISTORY.md)

A version on an OpMode is evidence of a named artifact. It need not identify a
whole-robot release. Git contains generic commit messages and bundled imports.
Do not fill gaps by interpolation.

| Period | Recoverable evidence |
|---|---|
| Foundations | Encoder and motor APIs in [motor autonomous notes](../TeamCode/README_MOTOR_AUTONOMOUS.md), [Blocks guide](../TEAMCODE_GUIDE.md), TwoPodLocalizer update `be36e0f` and RPM work `9070869`. Assignment to V1 is unresolved. |
| V2–V5 | [Road Runner notes](../TeamCode/ROAD_RUNNER_SETUP.md) name Forward IMU Test V2. [ForwardCheckV3](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ForwardCheckV3.java) and [ForwardCheckV5](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ForwardCheckV5.java) identify a 12-inch check and Hub yaw variant. V4 details unresolved. Pinpoint V2 is also a hardware designation. |
| V6 | `2463d99` and [field integration](../V6_README.txt), [V6.2 notes](../Guides/V6_2_README.txt), [V6.8 robot and camera lab](../Guides/V6_8_README.txt). V6.3 is mentioned as earlier ramp/pulse diagnostics. |
| V7–7.1 | `6d12b28`, [empirical motion and stability](../V7_README.txt), [pose calibration](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PoseCalibrationLab.java). Hardware offsets remain candidates. |
| V8 | [Identification](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelIdentificationLab.java), V8.3 Model Flywheel, V8.4/8.4.1 speed, V8.5 headroom, V8.6 target, V8.7 recovery and V8.9 encoder observation. No complete release ledger for intermediate revisions. |
| V9 | [V9.0 offline analysis](../README.txt), V9.1 adaptive feedforward, V9.2 concurrent load, V9.3 no-ball suite, V9.4 model session, V9.5 virtual scheduling, [V9.6 movement integration](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ModelOdometryIntegrationLab.java), [V9.7.1 pose lifecycle](../TeamCode/QUICK_START.txt). Virtual exits are not observed balls. |
| V10.0–10.1 | Team roadmap assigns mathematical Blocks and geometric planning. [ModelDriveBlocks](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ModelDriveBlocks.java) and [HiveAim](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HiveAim.java) exist. Exact release attribution and accuracy are unresolved. |
| V10.2–10.3.4 | [Ready Shot Auto](../V10_2_REFERENCE.txt), [guided calibration](../V10_3_REFERENCE.txt), [10.3.1 fix](../V10_3_1_REFERENCE.txt), [10.3.4 simple lab](../READ_ME.txt). Do not infer missing patch contents. |
| V10.3.5–10.3.8 | [Archived sessions](EXPERIMENTAL_FINDINGS.md) through 1037, `e983f73` source baseline and `ac6622b` reliability instrumentation. Four V10.3.8 sessions measured. |
| V10.3.9 | [Three Ball Timing](V10_3_9.md) adds per-call profiling, snapshot-based encoder reads, paced sampling and pulse-linked recovery. Installed and registered. Physical validation pending. |
| V10.4–10.7 | [10.4 ShootingFollowupLab](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ShootingFollowupLab.java) exists as staged shooting experiments. Integrated movement validation remains proposed. Then investigate unified RPM/Transfer, complete autonomous trials and extended TeleOp response. |

[Future research](FUTURE_RESEARCH.md) defines V11 intelligent shooting, V12 motion,
V13 aiming, V14 localization, V15 power, V16 strategy, V17 digital twin and V18
integration. Treat these as conditional milestones. Require evidence of benefit
over the preceding baseline before promoting any implementation.
