# FTC TeamCode replacement

## RPM Blocks correction for persistent underspeed

The existing holdFlywheelRpm(2250, 50) block now enables bounded encoder-based
bias correction for the reported 2000-2200 RPM underspeed. Its logical target
and raw readiness tolerance remain selected by your Blocks inputs. Install
the complete TeamCode folder so all four changed Java files stay together.
See README_RPM_Hold_Fix.md for behavior and physical testing instructions.

## Your elapsed-time shooting routine

Use README_Timed_Auto.md with your native intake motor testmotor1 and CR
servo transfer. Start the RPM hold and RPM-gated feed at START, reverse clear
from 20 to 21.5 seconds, and forward feed with a timed shake from 21.5 to
24.5 seconds. Stop the shooting mechanisms and run your existing parking
blocks at 24.5 seconds. Shake.startTimed includes recentering in its budget.
Native drive settings are restored after shaking.

## Bounded shake at the shooting position

Use **Java Classes > Shake**. Start with `Shake.run(90, 0.20, 0.30, 1)`
for one small left/right cycle; use axis 0 for forward/backward. The launcher
and RPM-gated servo monitors continue. The shake holds heading, reverses
without waypoint pauses, and recenters on successful completion. Read
**README_Shake_Blocks.md** for limits, background start, and block order.

## General servo Blocks with live RPM monitoring

Use **Java Classes > Servos** to choose any configured servo by name.
`powerReady` and `positionReady` return immediately and keep monitoring
RPM in the background. `pulse` is a bounded statement for IF/REPEAT/WHILE.
Ordinary `power` and `position` also work without an RPM hold. Read
**README_Servo_Blocks.md** for inputs, examples, and the freshness/settling checks.
Existing RPM and Transfer block signatures remain compatible.

## Continuous-rotation transfer Blocks update

Use **Java Classes > Transfer** for the CR-servo feeder. `Transfer.feed` is a
normal statement that fits IF/REPEAT/WHILE; `Transfer.ok` is its Boolean result.
The feed block waits for the held RPM, pauses the servo on a failed readiness
sample, stops at the powered-time limit, and waits for settled RPM recovery.
See **README_Transfer_Blocks.md** for exact inputs, installation and Autonomous
block order. Pulse duration must be calibrated; completion does not count balls.

## Resolving missing flywheel methods in Android Studio

The tester and its controller must come from the same release. This archive
contains both. The controller has `setToleranceRpm(double)` and both
`showShotTelemetry(Telemetry)` and `showShotTelemetry(Telemetry, double)`.

Open `FlywheelRpmTest.java` in the project you are building. Hold Ctrl and click
`FlywheelShooter` to open the exact controller definition Android Studio is
resolving. Replace that file's entire contents with the matching
`advanced/FlywheelShooter.java` from this archive if those methods are missing.
Both files must declare `package org.firstinspires.ftc.teamcode.advanced;`.
The source path is `TeamCode/src/main/java/org/firstinspires/ftc/teamcode/advanced/`.
Check that extraction did not place a second TeamCode folder inside the module.

Save all changed files, sync Gradle, and rebuild. Use the latest Build Output
to identify remaining compiler failures. Editor warnings can remain visible
while Android Studio indexes the project. If Ctrl-click opens an unexpected
project folder or an older controller, update that actual file rather than
an extracted copy elsewhere.

This release also uses an explicit null check for the queued-shot display and
marks the test class as used through FTC's runtime annotation discovery. These
changes address the two editor warnings without changing gamepad controls.

## Gradle build fix

TeamCode now overrides the shared API 30 compile setting with `compileSdkVersion 34`
in `TeamCode/build.gradle`, after the common FTC scripts are applied. This meets
all 19 minimum compile API requirements in the reported AAR metadata error.
The FTC runtime `minSdk` and `targetSdk`, dependency versions and Java source files
are unchanged by this build fix.

After copying this TeamCode folder, install **Android 14 / API 34** under
**Tools > SDK Manager > SDK Platforms** in Android Studio if it is missing.
Apply the installation, sync the project with Gradle, and build again.
Replace the module's `build.gradle` as well as its sources; copying Java files
alone will not apply this correction. Keep the FTC project's supplied Gradle
wrapper and Android Gradle plugin versions.

Validation checked all 19 dependency requirements against the new compile API,
the placement of the override after the shared scripts, and byte-for-byte
preservation of the last validated robot code. A full Android Gradle build could
not be run here because this workspace has no Gradle installation or Android SDK.

## Latest release: live RPM settings and continuous Blocks hold

This complete TeamCode module includes the RPM stability fix, live shooter telemetry, distance/tolerance tester controls, and the current Hive aim/automatic RPM code.

- Both RPM Blocks and **Advanced - Flywheel RPM Test** display the effective tolerance, selected/active target, and actual encoder RPM from the same controller values used by READY.
- A changed tolerance immediately resets the settle check. Repeated identical inputs do not restart it.
- When the flywheel is off, the last selected target stays visible with **OFF**. The actual RPM keeps updating during spin-down. A fault remains visible and cannot restart the wheel without an explicit stop/reset.
- Shooter telemetry replaces its previous rows, including with telemetry auto-clear disabled. Other driver telemetry is preserved.
- The Java tester still shows distance, test/assist state and trial results. Its stick clicks adjust tolerance by 10 RPM and its D-pad distance adjustments move by 1 inch, with hold-to-repeat.
- Blocks holds one fixed native velocity target, skips the software ramp and avoids overspeed coast/restart cycles. Existing Java test recovery-assist controls remain available for comparative trials.

The block names and parameters are compatible with existing projects. `Allowed Extra RPM` now selects the readiness tolerance; it does not impose a mechanical maximum RPM. `showRpm()` refreshes the encoder before displaying, and `flywheelReady()` checks a fresh sample.

If you have changed your robot-specific settings locally, carry those measured values into the corresponding settings files before deployment. In particular, preserve drivetrain calibration, camera mount/lens settings and launcher geometry. The included settings are the last values available in this project.

Software validation: all 72 production Java files compiled. Live telemetry checks, real FTC SDK telemetry retention/clear behavior, Blocks stability, gamepad adjustment/triple-shot workflows, logging, Blocks discovery, fault/stop behavior, and the 262 adaptive Hive assertions passed. Physical hold accuracy still needs testing on the robot.

Copy the `TeamCode` folder in this ZIP into the root of your Android Studio FTC project so it merges into your current `TeamCode`. This archive includes the complete TeamCode module and the advanced OpModes. Build and install the Robot Controller app on the Control Hub. This package uses the current project's FTC SDK 12 and Road Runner 1.0.1 dependencies and its calibrated `MecanumDrive` and `TwoPodLocalizer`.

## Driver Station programs

| OpMode | Controls and behavior |
|---|---|
| **Advanced - Route Auto** | During INIT, D-pad left selects straight 24 inches, up and down select mirrored 36-inch S-curves, and right selects score and park. START runs the selected route once. Gamepad 1 BACK cancels. |
| **Advanced - Aim and Drive** | Gamepad 1 left stick drives, right stick turns, LB holds AprilTag aim, and RB slows the drive. Press X at rest to save the current pose. Press Y at rest to drive back to it. Either stick or LB cancels the return. Gamepad 2 RB toggles the flywheel RPM hold. |
| **Hive - Aim and Shoot** | Current camera-based aim and automatic RPM model. See `README_Hive_Aim.md` for mount measurements, the known-shot anchor and controls. |
| **Advanced - Flywheel RPM Test** | Hold gamepad 1 LB to spin. A requests one shot and B starts a three-shot test. Release LB to adjust RPM, shot distance, or recovery assist. X/Y records hits and misses. |
| **Robot - Launcher Motor Test** | On gamepad 1, D-pad left/right selects `launch1`/`launch2`. Hold LB for a short motor pulse. Both encoder deltas appear under Last pulse. |

## Start on the mat

1. Tape the chassis center at the start and point the fork along the +X direction. The robot's left is +Y. Angles increase counterclockwise. All route coordinates are in inches from that start.
2. Run **Route Auto** with D-pad left. The center target is `(24, 0)` at 0°. Compare the tape measurement to the displayed endpoint. D-pad up or down then runs a continuous spline through `(18, ±8)` to `(36, 0)`. The robot rotates along the spline and settles at the final pose.
3. Try **Aim and Drive** with the webcam streaming and the flywheel off. Start about 15° off a practice target and hold LB. Then strafe left and right while holding LB. Aim telemetry shows heading error, estimated range, and camera frame age. The right stick takes over the turn immediately. A brief loss of vision allows up to 450 ms of odometry-based steering. Feeding requires a fresh, settled aim for an aimed shot.

## Set up the camera and launcher

Edit `AdvancedSettings.java` before building, or set its values in FTC Dashboard before INIT.

- **Camera geometry.** The defaults are `Webcam 1` and a level, rear-facing webcam. Measure `CAMERA_FORWARD` and `CAMERA_LEFT` from the chassis center to the lens, and `LAUNCHER_FORWARD` and `LAUNCHER_LEFT` to the exit. An item 4 inches behind center and 1 inch left has forward −4 and left +1. Set the yaw of each in degrees from the fork direction. Measure pitch with positive values when the camera points up. Mount the webcam level side to side.
- **Pick the target.** For a single practice tag, use `TAG_ID`. For a printed tag, set `TAG_SIZE_INCHES` to the measured black square width. SDK 12 assumes 2 inches for tag 583. Set `TAG_SIZE_INCHES = 4.0` if you printed the 4-inch tag from the older sample sheet and it measures 4 inches. For a BIOBUZZ scoring cluster, set `TAG_CLUSTER` to `RED SCORING` or `BLUE SCORING`. If the actual scoring point differs from the tag or cluster center, set `GOAL_FROM_TAG_X` and `GOAL_FROM_TAG_Y` in the taped start axes.
- **Forward-facing webcam.** Set `CAMERA_YAW = 0` and `USE_MAPPED_GOAL = true`. Measure the visible reference tag's center and the scoring point in the same start coordinate frame. Enter those values in `REFERENCE_TAG_X/Y` and `MAPPED_GOAL_X/Y`. The tracker uses the measured offset between the two points.
- **Flywheel.** The bench settings use `launch1` in `REVERSE` and 28 encoder ticks per flywheel turn, measured from 84 ticks over three turns. The default target limit is 6,000 RPM in Java and Blocks. Use the measured RPM to check what your flywheel can reach and hold. `RPM_TOLERANCE` sets the maximum error allowed for readiness, also limited to 10% of the target, and `RPM_SETTLE_SECONDS` sets how long measured RPM must stay in that band.
- **Transfer.** The feed code expects a servo pusher. Once installed, set `FEEDER_SERVO` and its measured rest and push positions. `STAGED_BALL_SENSOR` can name a proximity-capable distance sensor installed at the pusher. Leave it blank if the driver verifies the ball is staged.

In **Aim and Drive**, tap gamepad 2 RB to hold the selected RPM or turn the flywheel off. Gamepad 2 B stops it and retracts the feeder. D-pad left selects `SHOT_RPM` and right selects `FAR_SHOT_RPM`. The default `SHOT_RPM` is 2,250 RPM from your successful single shots at the end wall. The second preset is still a 600 RPM bench value. A requests one aimed feed pulse while gamepad 1 holds LB. Y requests one manual feed pulse with LB released. Both require a stationary chassis and stable RPM. After each feed cycle, the wheel must settle at speed again.

## Tune and record flywheel RPM

Open **Advanced - Flywheel RPM Test**. The starting target is 2,250 RPM. Enter the measured end-wall shooting distance before recording trials. The running display shows tolerance, target RPM, actual RPM with READY or WAIT, shot distance, the selected test, and log status.

| Gamepad 1 | Control |
|---|---|
| Hold LB | Spin at the selected target. Release to stop the wheel and cancel the remaining shots. |
| D-pad up/down with LB released | Adjust by 25 RPM per step. Hold to repeat. |
| D-pad left/right with LB released | Adjust shot distance by 1 inch per tap; hold to repeat. |
| Left/right stick clicks with LB released | Decrease/increase RPM tolerance by 10 RPM per click. |
| RB with LB released | Toggle recovery assist for the next test. |
| A while ready | Request one configured pusher cycle. In a manual three-shot test, press A before feeding each ball. |
| B while holding LB | Start a three-shot test. |
| X/Y | Record a hit or miss. After a triple, score the shots in order. |
| BACK | Stop and exit. |

With a configured pusher, the triple feeds three times and waits for measured speed to settle between feeds. Settling is checked during the pusher's return so a recovered wheel can be used as soon as the feeder is ready. After the third feed, the wheel stays running while LB is held.

With manual feeding, hold LB until READY, press B, then press A before each ball. The test measures the speed dip and recovery before arming the next shot. X or Y can also confirm the shot. An eight-second wait without progress ends the triple. RPM alone measures the load on the wheel. A completed pusher cycle is recorded separately from your hit or miss.

Record repeated trials at the same distance with assist off, then on. Use the RPM drop, recovery time, and hits to choose the mode and setpoint that work on your robot. Enter your measured presets in `SHOT_RPM` and `FAR_SHOT_RPM`.

The Control Hub appends to `FIRST/data/FlywheelTuning.csv`. Existing rows are preserved when the additional columns are added. New rows include the burst and shot numbers, assist setting, RPM tolerance, PIDF values, average RPM, and RPM standard deviation along with the existing target, RPM drop, spin-up and recovery times, current, voltage, and hit or miss. Score a completed triple with X/Y in shot order. Pending results are saved as `UNSCORED` when you stop or begin the next test. Over USB with ADB, copy the file using `adb pull /sdcard/FIRST/data/FlywheelTuning.csv`.

For a ball fed outside the test's pusher, the X or Y mark saves a `MANUAL_SHOT` row. The RPM and electrical samples span the interval from ready speed or the previous mark through the current result and any recovery. An observed drop below ready speed supplies a recovery time.

The default readiness tolerance is ±30 RPM, limited further to 10% at very low targets. The wheel must remain inside that band for 0.22 seconds. Raw encoder readings determine readiness.

Recovery assist starts only after a wheel that was at speed drops below the ready band. It briefly adds up to `FLYWHEEL_RECOVERY_EXTRA_RPM` to the velocity command, also limited to 10% of the target and the 6,000 RPM ceiling. It ends when speed returns to the ready band or `FLYWHEEL_RECOVERY_SECONDS` elapses. The starting settings are 100 extra RPM and 0.12 seconds. Assistance starts disabled so the recorded trials can establish its effect on your wheel.

For further tuning, enter measured velocity-loop coefficients in `FLYWHEEL_PID_P/I/D/F` and enable `USE_CUSTOM_FLYWHEEL_PIDF` before INIT. The test logs the coefficients the Hub reports. The default uses the Hub's existing coefficients. PIDF tuning and actual recovery need verification on the robot. [FTC PIDF documentation](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)

## Use the flywheel in FTC Blocks

Build and install this TeamCode in Android Studio, then reopen the FTC Blocks editor. Look under **Java Classes → RPM**. In saved programs, replace flywheel blocks from the previous category with the matching RPM blocks.

| Block | Behavior |
|---|---|
| `holdFlywheelRpm(rpm, extraRpm)` | Hold the flywheel RPM continuously. The second input selects the READY tolerance, also limited to 10% of target at low RPM. Use target 0 to stop. |
| `setFlywheelRpm(rpm)` | Call after START to hold a target while later blocks run. Use 0 to stop. |
| `updateFlywheelToggle(rpm, togglePressed, stopPressed)` | Put this in a TeleOp loop and connect gamepad buttons, such as RB to toggle and B to stop. |
| `flywheelReady()` | Returns true after the measured speed settles. |
| `showRpm()` | Shows tolerance, target RPM, and actual RPM with a shot cue. Call near the end of the active loop to refresh the Driver Station display. |
| `waitForFlywheel(seconds)` | Waits for readiness and returns false if the wheel must stop on timeout. |
| `tryFeedOneBall()` | Requests one feeder cycle and reports acceptance. Use a single call per shot when the feeder is configured. |

For a flywheel-only Blocks program, call `holdFlywheelRpm(2250, 30)` after START and use your own feeder controls. The Hub continuously regulates 2,250 RPM as game pieces pass through. READY requires measured speed within ±30 RPM for 0.22 seconds. Normal overshoot does not cut the target to zero or add a higher recovery target. The selected velocity is applied immediately; physical spin-up still takes time. Use `flywheelReady()` to check the current measured shot cue. End the hold with target 0 or stop the OpMode.

The tolerance input is now used directly instead of being capped at the 30 RPM default. For example, `holdFlywheelRpm(2250, 50)` uses and displays ±50 RPM. The 10% low-speed guard remains: at 100 target RPM, an input of 50 produces an effective ±10 RPM readiness band. The one-input and toggle RPM blocks use `AdvancedSettings.RPM_TOLERANCE` when called. Use only one speed-setting method with one target/tolerance combination in a particular control loop.

For a live RPM cue, place `showRpm()` near the end of your active loop. The **Actual RPM** row shows **READY** once the speed settles and **WAIT** during spin-up, overspeed, or recovery. At 500 target RPM and 30 extra RPM, the tolerance is ±30 RPM with the default 0.22-second settling time.

For an autonomous sequence, call `setFlywheelRpm` after START, run the drive blocks, check `waitForFlywheel`, and request a feed only when ready. Use `setFlywheelRpm(0)` to end the hold when you are done with the wheel. Ending the OpMode stops the wheel and retracts the feeder.

## Edit the autonomous route

`SCORE_X`, `SCORE_Y`, and `SCORE_HEADING` set the shooting pose. `PARK_X`, `PARK_Y`, and `PARK_HEADING` set the final pose. The demo moves to `(24, 0, 0°)` and then to `(24, -18, 0°)`. To route through measured waypoints, edit `scoreApproach()` in `AdvancedRoutes.java`. The mirrored S-curves in that file show how to chain spline waypoints with independent path tangents and chassis headings.

Run **Score and park** as a dry drive test first. After testing the flywheel, pusher, and target on the robot, set `ENABLE_AUTO_FEED = true` to spin up during approach, settle the aim, feed once, and park. If the shot never becomes ready, the route skips it and parks. A motion failure ends the route. `PATH_SPEED`, `PATH_ACCEL`, `CORNER_ACCEL`, and `PATH_WHEEL_POWER` tune the motion separately. Start with the packaged settings and measure the endpoint after each change.

## Hidden Driver Station tests

These completed tests carry `@Disabled`. To restore one to the menu, remove its annotation and install a new build.

- Robot - Drive Commissioning
- Robot - Hardware Inventory
- Robot - Odometry Pod Test
- Robot - IMU Check
- Robot - Motor Check
- Robot - Localization Test
- Robot - Odometry Pose Test
- Robot - Odometry Route Test
- Robot - Odometry Strafe Test

## Verification

The Java sources compile together with your existing TeamCode against the FTC SDK 12 and Road Runner libraries. Desktop checks cover the gamepad workflows for manual and pusher triples, the three-feed limit, release and timeout behavior, recovery assistance, and preserving old CSV records during the upgrade. Use robot trials to measure RPM consistency, shot results, and recovery time.
