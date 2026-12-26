# Build and contribute

Use a short path such as C:\ftc. Start a separate clean clone for the review line. Keep original workspaces intact. Before publication use the local review bundle described in the private handoff. After publication use the team fork and select the reviewed branch or exact tag.

1. Install Git, Android Studio, JDK 17 or a compatible Studio runtime, Android platform 34 and build-tools 35.0.0. Accept SDK licenses locally. Point JAVA_HOME and ANDROID_HOME to your installations. The wrapper uses Gradle 9.1.0 and Android Gradle plugin 8.13.2.
2. Open the directory containing [settings.gradle](FTC_Robot_Project/FTCRobotController/settings.gradle). Sync dependencies with internet access. Keep SDK paths in untracked local.properties. Use **Build** only. Run and Debug may install the app.
3. In Windows PowerShell at the Git root of the review line run the following. Python 3.14 is the tested series. The older robot tags predate the root tools.

~~~powershell
py -3.14 -m venv .venv
.\.venv\Scripts\python -m pip install -r tools/requirements.txt
.\.venv\Scripts\python -B tools/check.py
.\.venv\Scripts\python -B tools/docs.py
Set-Location FTC_Robot_Project/FTCRobotController
.\gradlew.bat :TeamCode:assembleDebug
~~~

After dependencies are cached add `--offline`. Check every exit code. The APK appears in TeamCode/build/outputs/apk/debug. Java 8 source compatibility and Gradle deprecation warnings remain. For historical replay see [data access](docs/DATA.md).

## Review policy

Use one short-lived topic branch per task. Compare against the team fork, never push to FIRST upstream. Keep SDK changes separate. Include the Git base, hardware identity, changed inputs and outputs, test commands, failure cases, calibration impact and rollback in the pull request. Label simulations, replay and physical evidence individually. Preserve known failures. Review staged filenames and content including archives. Prefer a reviewed merge preserving snapshot ancestry if publishing the tags. Avoid squashing away milestone ancestry.

Any safety, wiring or control change needs team review and the [protocol](FTC_Robot_Project/FTCRobotController/research/TESTING_PROTOCOL.md). Deployment is separately authorized. Keep experimental work off the field until signed off. No automatic release, deployment or credential-bearing CI.
