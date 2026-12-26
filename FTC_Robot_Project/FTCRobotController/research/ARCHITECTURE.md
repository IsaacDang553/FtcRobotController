# Architecture and data lineage

[Notebook](CURRENT_STATE.md) · [Mathematics](MATHEMATICAL_MODELS.md) · [Protocol](TESTING_PROTOCOL.md)

## Code boundaries

The active Android Studio folder is `FTC_Robot_Project/FTCRobotController`.
Git lives two levels higher. [TeamCode](../TeamCode/build.gradle) is the Android
application module depending on FtcRobotController, Road Runner and Dashboard.
[SDK setup notes](../TeamCode/README_PINPOINT.md) describe FTC SDK 12.0.0.
The home lab uses Driver Station telemetry. The separate Windows laboratory dashboard
reads exported files and does not control motors.

| Path | Responsibility |
|---|---|
| [HomeShotLab](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/HomeShotLab.java) | RB edge, operator state, cap preferences, standstill sampling, marks and final observation |
| [HomeShotRoutine](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotRoutine.java) | Hardware ownership, checks, scheduling, samples, transfer timestamps, zero and restore in cleanup |
| [HomeShotSequence](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotSequence.java) | WAIT_READY → FEED → RECOVER, completion after three marked exits and final readiness, or abort |
| [HomeWatch](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeWatch.java) · [HomeShotInput](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeShotInput.java) | Timing and electrical classification, cap bounds, toggle edges |
| [HomeLabVoltageController](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/HomeLabVoltageController.java) | Stationary lab voltage command, separate from [FlywheelShooter](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelShooter.java) |
| [OdometryBlocks](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/OdometryBlocks.java) · [FieldOdometry](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/FieldOdometry.java) | Blocks entry points and pose ownership per OpMode |
| [ModelFlywheelBlocks](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/ModelFlywheelBlocks.java) · [ReadyShotAutoBlocks](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/ReadyShotAutoBlocks.java) | Experimental Blocks adapters. Verify behavior separately before combining them |
| [AprilTagAim](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/AprilTagAim.java) · [CameraCharacterization](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/CameraCharacterization.java) | Vision implementations exist. Camera installation, extrinsics and field accuracy remain unverified |

## Source defaults, pending physical confirmation

See the [hardware register](HARDWARE_CHARACTERIZATION.md) for transfer and flywheel
part numbers, shaft conventions, tentative ratios and migration restrictions.

The team describes a mecanum chassis with Control and Expansion Hubs. Prior ADB recovery
identified a Control Hub. Hub ports, Expansion Hub, pod mounting, gearing, sensor presence
and effective rotation signs require the active hardware configuration and physical checks.

- [AdvancedSettings](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/AdvancedSettings.java) expects `launch1`, reverse,
  28 counts/rev. The lab expects `transfer`, checks optional intake `testmotor1` and leaves
  it off. The optional staged sensor defaults to an empty name. The lab reads the first
  voltage sensor. A generic 6000 RPM configuration value is not the home lab limit.
- [MecanumDrive](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/MecanumDrive.java) maps logical leftFront → frontRight,
  leftBack → backRight, rightBack → frontLeft (reverse), rightFront → backLeft.
  These names are easy to misinterpret. Verify before changing any sign.
- [PinpointLocalizer](../TeamCode/src/main/java/org/firstinspires/ftc/teamcode/PinpointLocalizer.java) defaults to `pinpoint`,
  four-bar resolution, xPodLeft = −3.048 mm, yPodForward = −87.122 mm, reverseX false,
  reverseY true. FieldOdometry can use Hub yaw from `imu`. Repeated initialization
  at the same origin preserves pose. Rebase from a known pose only when stationary.

## Laboratory boundary

Control Hub `/sdcard/FIRST/data` → read-only ADB → `%USERPROFILE%\Documents\FTC-Lab`.
[Operator notes](../V10_3_8.md) cover file roles. `Start FTC Lab.cmd` selects one eligible
Hub. The external sync script compares MD5 on device, retains local SHA-256 revisions
under `raw/<device key>/<digest>/<filename>` and builds Dashboard.html and FTC-Analysis.zip.
The live collection can change. Use `FTC-Backup-V1037/Initial-Analysis.zip` for replication.
The private workspace backup and Git bundle share the same PC. Off-device redundancy
has not been established. Never distribute the private workspace ZIP as experimental data.

## Wireless development

With independent Hub power, run `Connect Control Hub WiFi.cmd` in the external FTC-Lab
folder for standalone Android Studio access. It refreshes nearby networks, uses the existing paired Hub Wi-Fi profile, waits for the
Hub subnet and verifies the ADB serial. Select 192.168.43.1:5555 in Android Studio.
Windows may report no internet. Return to normal Wi-Fi when done. An adapter on a
different LAN has no direct route to the Hub.

For experiments launch **Start FTC Lab.cmd** only. It prefers the paired USB device,
otherwise invokes the Wi-Fi launcher, and checks ro.serialno against the same hardware
identity before storing revisions. The Wi-Fi endpoint is never the archive key.
The console and status.json show scan results. Quit before switching back to home Wi-Fi.
See [timing guidance](TESTING_PROTOCOL.md).
