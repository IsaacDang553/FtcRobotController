# Pinpoint V2: complete matching TeamCode

Configured December 8, 2026 for a Pinpoint V2 and two goBILDA four-bar pods.
All 79 Java source files, the complete diagnostics folder, resources, module
Gradle files and existing robot code are included together.

## Install in your existing project

1. Close any old extracted copy of the project in Android Studio.
2. Copy this entire TeamCode folder into your FTC project's root, beside
   settings.gradle and FtcRobotController. Replace matching files. Include
   TeamCode/build.gradle. Do not create TeamCode/TeamCode.
3. Open that project, sync Gradle, then build and install TeamCode on the Hub.
   These files use the saved project's FTC SDK 12.0.0 and Road Runner 1.0.1.
   Install Android API 34 in SDK Manager if requested.
4. Use the matching complete project archive if you also need all root build
   files. Extract it separately and open its outer FTCRobotController folder
   containing settings.gradle. Do not import it as an extra module.

Existing local settings or Java edits made after the last saved project are
not available in this package. Carry any such measured settings into this copy
before deployment. Blocks programs and the active robot configuration reside
on the Hub; this source archive does not contain backups of them.

## Wiring and Hub configuration

With power off, connect the forward/backward pod to Pinpoint X and the sideways
pod to Pinpoint Y. Connect Pinpoint to an unused Control Hub I2C bus 1, 2 or 3.
In the Driver Station's active configuration, add the goBILDA Pinpoint Odometry
Computer on that bus and name it **pinpoint**, all lowercase. Keep the board
level and securely mounted, sticker side up, with both pods touching the floor.

The project uses the SDK's built-in Pinpoint driver. A separate driver source
file is not required. Previous Hub encoder inputs are bypassed in Pinpoint mode.

## Included configuration

| Setting | Value |
| --- | --- |
| MecanumDrive.PARAMS.useOdometryPods | true |
| MecanumDrive.PARAMS.usePinpoint | true |
| PinpointLocalizer.PARAMS.deviceName | pinpoint |
| Encoder preset | goBILDA_4_BAR_POD |
| PinpointLocalizer.PARAMS.reverseX | false |
| PinpointLocalizer.PARAMS.reverseY | true |
| PinpointLocalizer.PARAMS.xPodLeftMm | -3.048 |
| PinpointLocalizer.PARAMS.yPodForwardMm | -87.122 |

Pod offsets and directions are starting values carried over from the prior
two-pod setup. They need verification on the physical robot. The X-pod offset
is the forward pod's left/right displacement from your chosen robot tracking
center. The Y-pod offset is the sideways pod's forward/backward displacement
from that same center. Left and forward are positive. Offsets are millimeters,
not inches, and are measured from the tracking center, not the Pinpoint board.

The existing drive motor names, directions and mappings are retained. The
source maps physical FL to frontRight, BL to backRight, FR to backLeft and BR
to frontLeft. Keep the working Hub configuration associated with that code.
The open fork end remains the robot's front.

## First run

Select **Robot - Pinpoint Setup**. Keep the robot still during INIT. This
OpMode reads the Pinpoint without commanding motors and works during INIT
and after START.

| Button | Action |
| --- | --- |
| A | Zero displayed coordinates without recalibrating the IMU |
| B | Apply current settings, calibrate and zero while stationary |
| X | Reverse the forward pod and recalibrate while stationary |
| Y | Reverse the sideways pod and recalibrate while stationary |

Push forward and check that X increases. Push left and check that Y increases.
Turn left and check that cumulative degrees increase. Check a measured
24-inch push in each direction and a full turn near +360 degrees. Rotation
around the tracking center should cause little apparent X/Y translation.
Write any corrected directions or offsets into PinpointLocalizer.Params,
rebuild and install. Button/Dashboard edits are temporary and reset when the
Robot Controller app restarts. Repeat slow powered tests after these checks.

Existing movement Blocks select the matching tracking localizer. Creating
consecutive movements rebases coordinates without recalibrating the IMU
between them. Missing hardware, bad CRC, non-READY status and invalid pose
readings cause an error; pose-update failures attempt to stop all four wheels.

## Errors addressed

The matching MecanumDrive includes usePinpoint and createTrackingLocalizer.
The matching PinpointLocalizer includes reverseX/reverseY, resetAndCalibrate,
deviceStatus, firmwareVersion and appliedXOffsetMm/appliedYOffsetMm. All
diagnostics refer to these same files. The setup OpMode's unused-class editor
warning is suppressed because FTC discovers it through its TeleOp annotation.

Other older test OpModes retain their existing Disabled annotations. The
original Road Runner trajectory/feedforward parameters remain untuned;
Pinpoint setup does not supply new drive tuning.

## Verification

All 79 production Java files compile together with Java 8 settings against
the available FTC SDK 12.0.0, Road Runner and Dashboard dependency classes.
Pinpoint checks exercise coordinate resets, velocity frames, full-turn heading
wrapping, consecutive movements, calibration, invalid readings, native SDK
CRC handling and drivetrain stopping after tracking failure (63 assertions).
The exact packaged source files are checked against the compiled source tree.

A full Android Gradle APK build and physical robot testing were not performed
here. Build/install from Android Studio, then run the hand-push checks above.

Primary references:

- https://www.gobilda.com/pinpoint-v2-odometry-computer-imu-sensor-fusion-for-2-wheel-odometry/
- https://github.com/FIRST-Tech-Challenge/FtcRobotController

