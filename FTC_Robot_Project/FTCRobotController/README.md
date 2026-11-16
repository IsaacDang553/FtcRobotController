# FTC TeamCode replacement

Copy the `TeamCode` folder in this ZIP into the root of your Android Studio FTC project so it merges into your current `TeamCode`. This archive includes the complete TeamCode module and the advanced OpModes. Build and install the Robot Controller app on the Control Hub. This package uses the current project's FTC SDK 12 and Road Runner 1.0.1 dependencies and its calibrated `MecanumDrive` and `TwoPodLocalizer`.

## Driver Station programs

| OpMode | Controls and behavior |
|---|---|
| **Advanced - Route Auto** | During INIT, D-pad left selects straight 24 inches, up and down select mirrored 36-inch S-curves, and right selects score and park. START runs the selected route once. Gamepad 1 BACK cancels. |
| **Advanced - Aim and Drive** | Gamepad 1 left stick drives, right stick turns, LB holds AprilTag aim, and RB slows the drive. Press X at rest to save the current pose. Press Y at rest to drive back to it. Either stick or LB cancels the return. |
| **Advanced - Flywheel RPM Test** | On gamepad 1, release LB and use D-pad up or down to change the setpoint in 100 RPM steps. Hold LB to spin. Telemetry shows measured RPM, time to reach speed, and battery voltage. |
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
- **Flywheel.** The bench settings use `launch1` and 28 encoder ticks per flywheel turn, measured from 84 ticks over three turns. The RPM test starts at 500 RPM with a 600 RPM setpoint cap. Run it with the launcher empty and record target RPM, actual RPM, and time to speed.
- **Transfer.** The feed code expects a servo pusher. Once installed, set `FEEDER_SERVO` and its measured rest and push positions. `STAGED_BALL_SENSOR` can name a proximity-capable distance sensor installed at the pusher. Leave it blank if the driver verifies the ball is staged.

In **Aim and Drive**, gamepad 2 RB spins the flywheel. A requests one aimed feed pulse while gamepad 1 holds LB. Y requests one manual feed pulse with LB released. Both require a stationary chassis and stable RPM. Gamepad 2 B cancels the wheel and feeder. Release and re-hold RB to spin up again.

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

The Java sources compile together with your existing TeamCode against the FTC SDK 12 and Road Runner libraries. Desktop simulation checked both mirrored splines, endpoint settling, power limits, stall aborts, save and return, AprilTag tracking and loss, and the flywheel interlocks. Run the mat tests to verify actual camera offset, drive response, flywheel calibration, and feed timing on the robot.
