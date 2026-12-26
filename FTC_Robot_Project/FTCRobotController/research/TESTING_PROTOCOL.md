# Testing and operator protocol

> **Later review.** The team reports changed transfer hardware. No powered use or carryover of historical calibration. The 936d2e6 Android build passed in isolation. The unified lab remains incomplete. Two V10.3.9 sessions were subsequently archived and replayed. Earlier status statements below describe their original checkpoint.

[Notebook](CURRENT_STATE.md) · [Release instructions](../V10_3_8.md) · [Data audit](EXPERIMENTAL_FINDINGS.md)

## Before deployment

1. Record Git revision, review tracked changes, untracked source and build inputs.
   Preserve rollback source and installed APK. Verify package, signing certificate
   and compiled TeleOp name. Require explicit approval for each deployment.
2. Compile the pure Java sources and run [controller](../validation/ControllerCheck.java),
   [sequence](../validation/ThreeBallCheck.java) and [watchdog](../validation/HomeWatchCheck.java)
   checks following the release instructions. Use the three-ball scheduler test
   for this release. The historical HomeShotCheck constructs a one-attempt sequence.
3. With JAVA_HOME set to Android Studio's JDK and FTC_LAB_PARSER set to the external
   FTC-Lab folder, run `py -3 -B validation/home_reliability.py`.
   [The harness](../validation/home_reliability.py) substitutes a clock and SDK doubles
   in a temporary directory. Cover slow reads, writes, telemetry, loop delays,
   overcurrent, overspeed, operator stops, late marks, normal restart and fault lock.
4. Run `.\gradlew.bat --offline :TeamCode:assembleDebug`. Record build status separately
   from simulation and physical evidence. After an approved install verify the installed
   digest and runtime registration. Do not initiate physical tests remotely.

## Current lab gates

Read [HomeWatch](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeWatch.java), [routine](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotRoutine.java)
and [sequence](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotSequence.java) before proposing changes.
These are implemented software constraints, not independently validated machine ratings.

| Check | Implemented constraint |
|---|---|
| Time | Session 20.5 s including setup. Positive loop interval ≤250 ms. Sample age ≤100 ms at checked command boundaries. |
| Supply | 12.4–16 V at start, 11.5–16 V in operation. Motor voltage ≤6.65 V, duty ≤56%, rise ≤6 V/s, additional dynamic ceiling. |
| Current | Flywheel <7.5 A and no sustained ≥6 A for 0.25 s. Monitored motor sum <10 A. Each idle drive motor <3 A. Reject invalid or negative readings. |
| Speed | Raw RPM ≥−100 and <2350. After 2 s, duty >0.30 with RPM <100 faults. During feed, raw or filtered RPM <1500 aborts. |
| Readiness | Target 2250, raw ±100, filtered ±60 for ≥0.5 s. Staging gate if configured. Manual request required. |
| Transfer | 50–3000 ms setting, first default 1000 ms. Release stops the request. A cap requires release before another feed. No new pulse with ≤0.10 s remaining. |
| Motor ownership | Check aliases, mode, direction, idle auxiliary motors, power disagreement >0.01 and cleanup. Inspect fault details before any further run. |

## Supervised physical work, separately authorized

Start unloaded with the team present and mechanism ratings, configuration, area and
backstop checked. Confirm zero power, measured standstill and actual cooldown before
handling. No approved minimum cooldown time or validated temperature estimate exists.
Keep Lab Sync paused during precision timing. Never override a failed gate.

Select the installed revision locally under TeleOp → Diagnostics. V10.3.8 is
**Three Ball Reliability**. [V10.3.9](V10_3_9.md) is **Three Ball Timing**
and is the verified installation as of 2026-12-12.
Use the [control card](../V10_3_8.md). RB confirms cooldown and the displayed cap.
BACK or RB ends a session. Release A to stop feeding. X marks an observed exit,
B a confirmed unsuccessful attempt. Enter late marks before the next start or SDK STOP.
An unattended or ambiguous result stays unrecorded. A fault requires inspection.
No automatic restart.

Review unloaded stops, zero commands, timing and logs before a separately approved
loaded trial. Record battery ID, payload, mechanical changes, cooldown, surface and
trial ID in a copy of the [worksheet](../Guides/GroundTruth.csv). Vary one factor
at a time or randomize within documented blocks. Predefine success, missing-data
handling and stop criteria. Preserve early stops in the denominator where applicable.

After STOP run **Start FTC Lab.cmd**, wait for Last verified sync and refresh the dashboard.
For routine monitoring leave it open. Current-process RobotCore log messages gate
scans. A switch to $Stop$Robot$ schedules a check after three seconds. Missing
or ambiguous signals defer scanning until a confirmed stop (S). P toggles pause
between scans. Q quits. Logs can be delayed or lost and cannot prove standstill.
Close the launcher before precision work to eliminate monitoring traffic.
Verify the sample, events, timing and observation linkage. Compare threshold
crossings, command return intervals, missing marks, confirmed counts and recovery
per independent session. Investigate any watchdog, timing overrun or incomplete
cleanup before proceeding. No physical acceptance criteria have been passed by
V10.3.8 solely through compilation, simulated tests or installation.
