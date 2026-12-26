# FTC robotics • control and experimental research

We use an FTC mecanum robot to study how battery voltage, measured speed and the timing of sensor reads affect a shot. The robot runs Java. Offline Python tools replay recorded trials and test alternative strategies without sending motor commands.

**Physical reference — V10.3.9, Three Ball Timing** · **Development — paused unified lab** · **Competition approval — none documented**

[Engineering commands and skills](docs/TOOLS.md) · [Build and review](CONTRIBUTING.md) · [V10.3.9 release guide](docs/RELEASES.md) · [History](CHANGELOG.md) · [Roadmap](ROADMAP.md) · [Research notebook](FTC_Robot_Project/FTCRobotController/research/CURRENT_STATE.md)

## Project credits

**Isaac Dang (@IsaacDang553)** led the team's custom robotics project from the first engineering questions through implementation and testing. As the primary contributor, he directed the programming, ran physical tests, supplied the experimental data and decided which designs to pursue.

Isaac worked hand in hand with OpenAI Codex on implementation, debugging, numerical analysis, automated tests and repository tooling. Codex contributed substantially to that work. OpenAI ChatGPT helped plan the research and interpret results. Both tools helped draft documentation. The team builds on the FIRST FTC SDK and Road Runner.

## Start here

Clone the repository and open [FTC_Robot_Project/FTCRobotController](FTC_Robot_Project/FTCRobotController) in Android Studio. The repository root holds this guide, automation and desktop tools. The nested SDK README describes FIRST releases. For the tested baseline select `team-v10.3.9` in a separate clone. The stable reference is a stationary diagnostic program. A higher number or a Driver Station menu name does not establish field readiness.

| Area | Starting point | Evidence |
| --- | --- | --- |
| Driver and autonomous | [MecanumTeleOp](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/teleop/MecanumTeleOp.java), [CompetitionLeaveAuto](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autonomous/CompetitionLeaveAuto.java), [autonomous programs](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/autonomous) | Implemented. Confirm configuration, directions and field behavior separately. |
| Blocks and pose | [OdometryBlocks](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OdometryBlocks.java), [FieldOdometry](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FieldOdometry.java), [transfer](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/Transfer.java), [servo](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/ServoBlocks.java) | Inspect aliases, pod orientation and pose origin before combining programs. |
| Stationary flywheel | [HomeShotLab](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HomeShotLab.java), [routine](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotRoutine.java), [controller](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeLabVoltageController.java) | Installed and registered from the original V10.3.9 build. Two recorded spin-ups. |
| New laboratory | [Four draft classes](FTC_Robot_Project/FTCRobotController/TeamCode/src/main/java/org/firstinspires/ftc/teamcode/lab), [studio](FTC_Robot_Project/FTCRobotController/research/studio), [handoff](FTC_Robot_Project/FTCRobotController/research/laboratory/CHECKLIST.md) | Android compilation passed. No registered lab entry point or hardware adapter. |
| Simulation | [Digital twin](FTC_Robot_Project/FTCRobotController/research/offline), [coupled motion](FTC_Robot_Project/FTCRobotController/research/v10311), [robust planning](FTC_Robot_Project/FTCRobotController/research/v10312), [partial follow-up](FTC_Robot_Project/FTCRobotController/research/v10315) | V10.3.12 accepted offline. V10.3.15 remains exploratory. |

## Robot and data flow

**Transfer hardware has changed.** The Core Hex describes the archive only. The new motor, gearbox, encoder and coupling remain unverified. Do not use the existing transfer commands. Verify the provisional 1:1 flywheel ratio and actual ports against the [hardware register](FTC_Robot_Project/FTCRobotController/research/HARDWARE_CHARACTERIZATION.md).

~~~mermaid
flowchart LR
  DS[Local operator] --> O[HomeShotLab]
  H[Hub sensors] --> W[Watchdog and readiness]
  W --> O
  O --> P[Voltage PI and feed gates]
  P --> M[Motors]
  O --> C[CSV and event sidecars]
  C --> L[Read-only Lab Sync]
  L --> R[Private archive]
  R --> D[Offline replay and simulation]
~~~

[Architecture](FTC_Robot_Project/FTCRobotController/research/ARCHITECTURE.md) explains how the routine reads encoders, checks current and limits commands. The flywheel starts with feedforward voltage, then proportional and integral terms correct present and accumulated speed error. The operator requests feed. The original stop gates remain mandatory. Follow the [testing protocol](FTC_Robot_Project/FTCRobotController/research/TESTING_PROTOCOL.md) and obtain explicit authorization before hardware work.

## What the evidence supports

- **Measured on V10.3.8.** Four powered sessions produced nine operator-confirmed exits, two timeouts, one complete sequence and a stale-write fault. Observations do not independently establish exit times. [Trial breakdown](FTC_Robot_Project/FTCRobotController/research/V10_3_9.md)
- **Replayed V10.3.9.** A first-order model fitted on seven earlier sessions reduced pooled speed prediction error from 115.544 to 48.569 RPM on two archived runs. The robot had already completed both runs. This measures prediction accuracy. Both runs informed later comparisons.
- **Simulated.** Across 96 paired scenarios the damped split observer averaged 15.372 RPM tracking error versus 18.570 for PI. Its fast disturbance estimate was unreliable. Keep the physical controller unchanged. [Study and limitations](FTC_Robot_Project/FTCRobotController/research/v10315)

![Offline spin-up identification and model error comparisons](FTC_Robot_Project/FTCRobotController/research/offline/results/identification.png)

[Reproduce the analysis](docs/DATA.md) · [Lab Sync](tools/lab-sync) · [Decisions](FTC_Robot_Project/FTCRobotController/research/DECISION_LOG.md) · [SDK license](FTC_Robot_Project/FTCRobotController/LICENSE) · [Road Runner notice](FTC_Robot_Project/FTCRobotController/TeamCode/ROAD_RUNNER_UPSTREAM_LICENSE.txt)
