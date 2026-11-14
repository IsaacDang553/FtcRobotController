# Complete FTC robot project

This ZIP contains a complete Android Studio project built from the official
FTC SDK 12.0 release and your updated TeamCode module. It includes both
FtcRobotController and TeamCode, all shared Gradle files, the Gradle wrapper,
the SDK signing keystore, Road Runner dependencies and your organized programs.

## Replace the project

1. Close Android Studio. Keep your old project folder as a backup until this
   replacement builds and uploads successfully.
2. Extract `FTC_Robot_Project.zip` into `C:\FTC Robotics Controller\`.
   The ZIP creates the full FTCRobotController project folder.
3. In Android Studio choose File > Open and select:
   `C:\FTC Robotics Controller\FTCRobotController`
4. Choose the folder containing settings.gradle and BOTH TeamCode and
   FtcRobotController. Let Android Studio sync Gradle and download dependencies.
5. Select the TeamCode app and deploy it to the robot's Control Hub.

If extracting elsewhere, open the extracted FTCRobotController folder that
contains settings.gradle. No code copying between modules is needed.

## Project contents

| Path | Purpose |
| --- | --- |
| settings.gradle | Includes the two modules at their included folder locations |
| build.gradle | Android plugins and shared repositories, including Road Runner |
| build.common.gradle | Shared FTC app settings and signing configuration |
| build.dependencies.gradle | FTC SDK 12.0.0 dependencies |
| gradlew, gradlew.bat, gradle/wrapper/ | Included Gradle wrapper |
| FtcRobotController/ | Official SDK app support, resources and sample code |
| TeamCode/ | Your 36 Java files, organized and configured as before |
| TeamCode/START_HERE.md | Current test menu and robot setup |

The SDK's Gradle 9.1.0 wrapper and Android Gradle Plugin 8.13.2 are included
unchanged. Use Android Studio Narwhal 3 Feature Drop or newer and its bundled
Gradle JDK. Android Studio will use your computer's Android SDK location;
no path from another computer is included in this project.

Your existing motor directions, hardware names, IMU mounting, calibration
values and @Disabled choices are retained. Seven TeamCode OpModes are enabled;
thirteen later-stage classes remain hidden. See TeamCode/docs/PROGRAMS.md.

First use Hardware Inventory and Drive Commissioning to compare the Java
settings with your working Blocks TeleOp. Road Runner trajectory calibration
and physical strafe verification still need completion.

Robot configurations and Blocks programs stored on the Control Hub are separate
from the Android Studio project. This ZIP contains the Java project files
available from your uploads, with the complete official SDK project around them.

The Java compilation and layout checks are described in BUILD_VERIFICATION.md.
Android Studio must still perform the complete APK build on your computer.

SDK source and requirements:
https://github.com/FIRST-Tech-Challenge/FtcRobotController/releases/tag/v12.0
