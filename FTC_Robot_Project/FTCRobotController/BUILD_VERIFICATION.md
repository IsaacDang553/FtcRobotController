# Full project verification

Checked November 6, 2026.

The base is the official FIRST-Tech-Challenge/FtcRobotController v12.0 source
release. The root build.common.gradle and gradle.properties match your uploaded
versions. The only change to the official root build.gradle adds the Road Runner
Maven repository; the Android plugin versions remain 8.13.2.

The official TeamCode module is replaced by your organized TeamCode. Its 36
Java sources are byte-for-byte identical to the verified TeamCode(1).zip. Only
installation/verification documentation was adapted for this complete bundle.
All other 104 official files are unchanged, including the SDK framework module,
wrapper scripts/JAR, Gradle 9.1.0 distribution settings and debug signing keystore.
The original FTC SDK and Road Runner license files are included.

Checks passed:

- settings.gradle includes FtcRobotController and TeamCode, and both directories
  and build.gradle files exist at those exact relative locations.
- Both Android manifests parse, the wrapper JAR is intact and contains its entry
  point, and all shared Gradle/signing files are present.
- All eight FTC SDK dependency declarations use version 12.0.0. The existing
  Road Runner and Dashboard versions are retained.
- No TeamCode Java package/path mismatch or duplicate class remains. There is
  one active TeamCode source tree, without nested module copies.
- All 36 TeamCode Java files compiled together with Java 8 settings against FTC
  SDK 12 RobotCore, Hardware, FtcCommon and Vision, plus the installed Road Runner,
  Dashboard, Android, OpenCV and Kotlin dependencies.
- The compiled menu annotations identify the seven enabled TeamCode OpModes
  listed in TeamCode/START_HERE.md. Thirteen later-stage classes are disabled.
  The three disabled dynamic registrars return without registering any entries.

A complete Android APK build was not run because this environment has no Android
SDK installed. Open the complete project in Android Studio, let Gradle sync, and
build/deploy TeamCode on your computer. Physical strafe, mechanism and autonomous
route testing remain necessary.

Source:
https://github.com/FIRST-Tech-Challenge/FtcRobotController/releases/tag/v12.0
