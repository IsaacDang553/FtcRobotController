# Road Runner installation for your robot

This package merges into your existing FTC Android Studio project. It includes
Road Runner drive and tuning sources, your corrected MecanumTeleOp.java, and the
Gradle changes needed to add the libraries to TeamCode.

## 1. Copy the files

1. Extract RoadRunner_Install.zip into a temporary folder.
2. Find your existing project root: the folder containing the capitalized
   **TeamCode**, **FtcRobotController**, **gradlew**, and **settings.gradle**.
3. Copy the contents of the extracted folder into that existing project root.
   Merge the TeamCode folders and replace the supplied files when Windows asks.
   Keep your existing project as the project open in Android Studio.
4. Select **File > Sync Project with Gradle Files**, or **Sync Now** if shown.
   Connect the laptop to the internet for the dependency downloads.
5. Build and upload the **TeamCode** app to your powered Control Hub.

The supplied project-level build.gradle retains your Android plugin version
8.13.2 and existing settings. It adds the Road Runner Maven repository and applies
road-runner-teamcode.gradle. That companion script adds these libraries only to
TeamCode after its Android plugin is ready:

| Library | Version |
|---|---|
| Road Runner FTC integration | 0.1.25 |
| Road Runner core | 1.0.1 |
| Road Runner actions | 1.0.1 |
| FTC Dashboard | 0.5.1 |

Your existing TeamCode/build.gradle and FTC SDK dependencies stay in place.
The package supplies the separate drive/localizer/messages/tuning source files
that the dependency declarations need. It can also be used alongside the
standalone motor, IMU and color diagnostics already in your project.

If Gradle reports a conflicting Road Runner version, send the exact error and
your TeamCode/build.gradle. The script checks for incompatible existing direct
dependencies rather than silently replacing them.

## 2. Robot settings already applied

The **open fork end is FRONT**. These settings match the latest uploaded
RobotMotorCheck.java:

| Hardware name | Hub and motor/encoder port | Motor direction |
|---|---|---|
| frontLeft | Control Hub 0 | REVERSE |
| backLeft | Control Hub 1 | FORWARD |
| frontRight | Expansion Hub 3 | FORWARD |
| backRight | Expansion Hub 2 | FORWARD |

- The internal Control Hub BHI260AP is configured as **imu**.
- Hub mounting: **logo RIGHT, USB DOWN**.
- The selected localizer is **MecanumDrive.DriveLocalizer**, using the four drive
  encoders and the Hub IMU. The separate pods can be configured later.
- Each Road Runner encoder wrapper uses its corresponding motor direction.
  The library RawEncoder removes the SDK's direction adjustment internally;
  this wrapper setting preserves the signed readings seen in RobotMotorCheck.
- MecanumTeleOp.java's backLeft direction is aligned with the motor diagnostic.
- MecanumMotorDirectionDebugger starts at **15% power**.

Confirm physical wheel rotation toward the open forks after installation.
In the direction debugger, **X = frontLeft**, **Y = frontRight**,
**B = backRight**, **A = backLeft**. Raise the drive wheels for that check and
release each button before selecting another wheel. Your existing
RobotMotorCheck remains the preferred diagnostic for its single-button lockout.

## 3. First calibration: ForwardPushTest

Select **TeleOp > ForwardPushTest** in the **quickstart** group after uploading.
This test reads the encoders while you push; the drive constructor sets motor
power to zero and the test makes the wheels free to roll.

1. Put the robot on a flat practice surface, facing along a straight measured line.
2. Mark a starting reference point on the chassis and a line exactly **24 inches**
   ahead of that reference. The reference can be the robot's center.
3. Tap **INIT**, hold the robot still, then tap **START**.
4. Push the robot straight forward toward its open forks until the same chassis
   reference has traveled **24 inches**. Keep the heading steady and let the
   wheels roll without slipping.
5. Before pressing STOP, record **ticks traveled** from the screen.
6. Send that reading and the measured distance. A forward push should produce
   positive ticks. If it is negative or close to zero, send the reading before
   changing the scale.

For a positive reading, the calibrated forward scale is:

```text
MecanumDrive.PARAMS.inPerTick = actual distance in inches / ticks traveled
```

Save calibrated values into MecanumDrive.java. Changes made in Dashboard are
temporary until copied into the source. The original timed motor test's roughly
500 ticks in five seconds established encoder response; the measured push
establishes distance per tick.

## 4. Continue tuning in order

The current inPerTick = 1 and lateralInPerTick = 1 are placeholders.
trackWidthTicks, feedforward terms and feedback gains still require tuning.
The initial path limits are 20 in/s, accelerations from -15 to +15 in/s^2,
and angular velocity/acceleration limits of pi/2 in radian units. These are
conservative starting limits for later powered path tests.

For the selected drive-encoder mecanum localizer, follow this sequence:

1. Verify directions and encoder signs.
2. ForwardPushTest: forward inches per tick.
3. LateralPushTest: sideways inches per tick.
4. AngularRampLogger: turning geometry and feedforward values.
5. ManualFeedforwardTuner: refine power versus speed and acceleration.
6. ManualFeedbackTuner: tune tracking correction.
7. LocalizationTest and SplineTest: validate pose tracking and paths.

Start with the manual push test above. The powered ramp and trajectory tuners
need room for motion and a ready STOP button. Use the complete official guide:
https://rr.brott.dev/docs/v1-0/tuning/

ForwardRampLogger and LateralRampLogger are for dead-wheel localization; choose
the drive-encoder steps for the current configuration. The Pinpoint, OTOS and
other localizer sources are included as upstream support files and are inactive
with the selected drive localizer.

Body dimensions are currently reported as 18 x 18 inches, with height about
12 inches. Use the completed robot's footprint for route clearance. Calibrate
turning geometry from encoder and IMU measurements before setting trackWidthTicks.

After drive tuning, continue the yellow-ball sensor calibration, intake/transfer
tests and measured autonomous route. Road Runner provides motion tracking;
camera and close color detection still need their own calibration.

Your earlier Driver Station screenshot showed an obsolete-app warning. Match
the Driver Station app version to the Robot Controller version shown in Manage
(12.0 in your screenshot) using the REV Hardware Client.

## 5. Sources, changes and validation

Official installation guide:
https://rr.brott.dev/docs/v1-0/installation/

Quickstart sources are pinned to commit
6e63a7792e9bb6958798bf46fc03d84765b50c51 of:
https://github.com/acmerobotics/road-runner-quickstart

The upstream license is included in ROAD_RUNNER_UPSTREAM_LICENSE.txt.
Local source adaptations are the hardware lookup names, motor and encoder
directions, IMU mounting, initial motion limits, the direction-debugger power,
and absolute-value normalization of signed manual wheel powers. Your corrected
TeleOp is also supplied. Other user source files remain in the existing project.

Prepared Java sources were checked with Java 8 target compatibility against the
real FTC SDK 12.0.0 RobotCore, Hardware and FtcCommon APIs and the library versions
listed above. Behavioral checks exercise signed motor-power normalization,
encoder-sign handling and mounting constants. Gradle configuration checks use
Gradle 8.13 with a fixture Android-plugin substitute to check plugin ordering,
dependency deduplication, existing SDK dependency preservation and TeamCode scope.

Android Studio's full project sync and APK build are still required. Physical
calibration, tracking accuracy, robot clearance and the complete autonomous
mission require testing on your robot.
