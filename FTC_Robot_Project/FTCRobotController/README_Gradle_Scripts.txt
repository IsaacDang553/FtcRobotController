FTC Gradle scripts and wrapper

Copy all contents of this ZIP into the root of your EXISTING FTC Android Studio
project, preserving the folder structure, and replace matching files. The correct
root contains settings.gradle, TeamCode, and FtcRobotController. In the build log
you provided, that folder is:
C:\FTC Robotics Controller\FTCRobotController\FTC_Robot_Project\FTCRobotController

Files named build.gradle belong in different folders. The root build.gradle,
TeamCode/build.gradle, and FtcRobotController/build.gradle are distinct files;
keep their ZIP paths. The ZIP has no extra enclosing project folder.

Includes all seven .gradle scripts, gradle.properties, both wrapper properties
and JAR, and the Windows/Unix wrapper launchers. This is a scripts-only update
for your existing complete project.

Compile API: 34 in the shared script and both modules.
Gradle wrapper: 9.1.0. Android Gradle Plugin: 8.13.2. FTC dependencies: 12.0.0.
Runtime minSdk: 24. Runtime targetSdk: 28.

After copying, save files in Android Studio, confirm Android SDK Platform 34 is
installed, select File > Sync Project with Gradle Files, and build TeamCode.
Use the project's wrapper rather than a separately installed Gradle version.

The scripts and wrapper are byte-for-byte copies of the latest complete project.
Archive integrity and version/settings checks passed. A full Android APK build
still needs to run on your computer, which has the installed Android SDK.
