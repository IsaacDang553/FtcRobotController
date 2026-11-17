# FTC TeamCode replacement

Copy the `TeamCode` folder in this ZIP into the root of your Android Studio FTC project so it merges into your current `TeamCode`. This archive includes the complete TeamCode module and the advanced OpModes. Build and install the Robot Controller app on the Control Hub. This package uses the current project's FTC SDK 12 and Road Runner 1.0.1 dependencies and its calibrated `MecanumDrive` and `TwoPodLocalizer`.

## Driver Station programs

| OpMode | Controls and behavior |
|---|---|
| **Advanced - Route Auto** | During INIT, D-pad left selects straight 24 inches, up and down select mirrored 36-inch S-curves, and right selects score and park. START runs the selected route once. Gamepad 1 BACK cancels. |
| **Advanced - Aim and Drive** | Gamepad 1 left stick drives, right stick turns, LB holds AprilTag aim, and RB slows the drive. Press X at rest to save the current pose. Press Y at rest to drive back to it. Either stick or LB cancels the return. Gamepad 2 RB toggles the flywheel RPM hold. |
| **Advanced - Flywheel RPM Test** | Hold gamepad 1 LB to spin. Release LB to select RPM, enter shot distance, or change the ramp rate. The test records spin-up and can record shot results with a configured feeder. |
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

In **Aim and Drive**, tap gamepad 2 RB to hold the selected RPM or turn the flywheel off. Gamepad 2 B stops it and retracts the feeder. D-pad left selects Near (`SHOT_RPM`) and right selects Far (`FAR_SHOT_RPM`). The included 500 and 600 RPM values are bench presets. A requests one aimed feed pulse while gamepad 1 holds LB. Y requests one manual feed pulse with LB released. Both require a stationary chassis and stable RPM. After each feed cycle, the wheel must settle at speed again.

## Tune and record flywheel RPM

1. Open **Advanced - Flywheel RPM Test** with the launcher empty. On gamepad 1, release LB and tap D-pad up/down to change the target by 25 RPM. Hold up/down to repeat the steps. Hold LB until you see **READY RPM**, then release to stop. BACK exits the test.
2. Tap RB with LB released to compare the normal ramp with half its rate. The defaults are 1,000 and 500 RPM/s. Compare spin-up time, sampled peak current, and minimum battery voltage at the same setpoint. Current measures electrical load. The optional `FLYWHEEL_CURRENT_LIMIT_AMPS` setting stops the wheel after sustained current above the limit. Its default of 0 keeps current monitoring enabled and leaves the cutoff disabled.
3. Tape a repeatable shot location and enter its distance using D-pad left/right in 6-inch steps. Hold LB until you see **READY RPM**. Feed one game ball with your setup, or tap A if you configured the pusher for this test. Tap X for a hit or Y for a miss while LB is held. The test saves the result and any sampled RPM recovery. Score each ball before feeding another.
4. Record several shots per RPM at the same location. The Driver Station compares hit rates for RPMs with at least three scored shots at that distance in the current run. Enter your measured presets in `SHOT_RPM` and `FAR_SHOT_RPM`.

The Control Hub appends to `FIRST/data/FlywheelTuning.csv`. Logs created before the flywheel direction was recorded are replaced once on initialization. Rows include session and trial IDs, distance, target and measured RPM, ramp setting, spin-up time, RPM drop after a feed, time to recover, sampled peak current, minimum battery voltage, any driver-marked result, and the configured flywheel direction. A pusher trial without a hit or miss is saved as `UNSCORED` when you move to the next shot or stop. Over USB with ADB, copy the file using `adb pull /sdcard/FIRST/data/FlywheelTuning.csv`.

For a ball fed outside the test's pusher, the X or Y mark saves a `MANUAL_SHOT` row. The RPM and electrical samples span the interval from ready speed or the previous mark through the current result and any recovery. An observed drop below ready speed supplies a recovery time.

## Use the flywheel in FTC Blocks

Build and install this TeamCode in Android Studio, then reopen the FTC Blocks editor. Look under **Java Classes → FlywheelBlocks**.

| Block | Behavior |
|---|---|
| `holdFlywheelRpm(rpm, extraRpm)` | Run the flywheel alone. The target stays active between blocks and the motor coasts when the measured RPM exceeds the target by more than the allowed extra RPM. Use 0 as the target to stop. |
| `setFlywheelRpm(rpm)` | Call after START to hold a target while later blocks run. Use 0 to stop. |
| `updateFlywheelToggle(rpm, togglePressed, stopPressed)` | Put this in a TeleOp loop and connect gamepad buttons, such as RB to toggle and B to stop. |
| `flywheelReady()` | Returns true after the measured speed settles. |
| `waitForFlywheel(seconds)` | Waits for readiness and returns false if the wheel must stop on timeout. |
| `tryFeedOneBall()` | Requests one feeder cycle and reports acceptance. Use a single call per shot when the feeder is configured. |

For a flywheel-only Blocks program, call `holdFlywheelRpm(500, 30)` after START and use your own feeder controls. The Hub holds the 500 RPM target as game pieces pass through. If the measured speed exceeds 530 RPM, motor drive pauses until speed falls to 515 RPM or lower, then velocity control resumes. The cutoff reacts to encoder readings, so the highest speed depends on the measured response of the wheel. Use `flywheelReady()` to check whether it has settled again. End the hold with `holdFlywheelRpm(0, 30)` or stop the OpMode.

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

The Java sources compile together with your existing TeamCode against the FTC SDK 12 and Road Runner libraries. Desktop checks cover route and aim behavior, flywheel spin-up and overspeed recovery, feed interlocks, FTC Blocks method discovery, and CSV trial recording. Use the robot tests to measure actual wheel speed, current, and feed timing.
