V6 FIELD ODOMETRY — FIRST INTEGRATION PATCH
Based on the uploaded TeamCode(1).zip source files.

INSTALL
1. Back up the current TeamCode source (including the previous turn-tolerance patch).
2. Extract this archive. Merge the supplied TeamCode/src/main/java directory into the
   same directory of your existing project. Replace the five matching Java files and
   add FieldOdometry.java. Do not replace the full TeamCode folder.
3. Build the entire Android Studio FTC project and deploy. Reconnect/refresh FTC Blocks.
4. Keep old autonomous and V5 diagnostic OpModes as backups. Do not use old standalone
   Java autos as if they already share the new field pose.

FIELD MODE
Call initializeOdometry(X, Y, headingDegrees) once AFTER START, while stationary.
Use a known starting pose; values are inches and degrees. Robot front = fork end.
0 degrees faces field +X; 90 degrees faces field +Y; positive angles turn left.
There is no preassigned competition field origin, goal or parking coordinate.
Existing Blocks without initialization retain their old relative coordinate semantics.
When initialized, relative blocks and joined sequences use the same estimated field pose.
New absolute blocks require successful initialization. No state carries across OpModes.

NEW BLOCKS (all under OdometryBlocks)
initializeOdometry(x, y, heading): boolean
resetPose(x, y, heading): boolean — only use at a physically known stationary pose
getX(), getY(), getHeading(): number; NaN on failure
updateOdometry(): boolean — sample without commanding motors
driveTo(x, y, maxMotorPower): boolean — hold current heading
turnTo(heading, maxMotorPower): boolean — shortest signed turn, not a full revolution
moveToPose(x, y, heading, maxMotorPower): boolean — translate, then turn and check pose
Use IF blocks or equivalent failure guards; do not ignore returned false.
For intentional 360-degree rotations keep turnDegrees(360, power).

FIRST POWERED TEST — open clear floor, low power, tape reference at robot center.
1. initializeOdometry(0, 0, 0); expected (0,0,0).
2. driveForward(12, 0.35); expected (12,0,0).
3. turnTo(90, 0.30); expected near (12,0,90).
4. driveForward(12, 0.35); expected (12,12,90).
5. driveTo(0, 0, 0.35); expected near (0,0,90).
6. turnTo(0, 0.30); expected near (0,0,0).
Stop at the first false. Log measured endpoint and physical distance/heading.
Read X, Y, heading after each step. Small center drift during turns is possible.
In a separate run, initialize(10,-8,90), then test a joined forwardStep(12,0.35),
turnStep(-90,0.30), forwardStep(12,0.35). Expect roughly (22,4,0).
Test runRoundedSequence only after the plain sequence passes.

LIMITATIONS AND GUARDS
- This is an opt-in field mode to preserve existing legacy Blocks routines.
- Pose is refreshed during moves and when read/updated, not by a background loop.
  Keep the chassis stationary between commands; do not directly drive motors, reset
  IMU, or rotate the chassis outside V6 controls. Large unobserved rotation can alias.
- Shake retains its old behavior in non-field mode but is blocked in V6 field mode:
  its old independent drivetrain/localizer could reinitialize yaw and conflict with V6.
  The existing flywheel/servo Blocks and unrelated files are not modified.
- Failed/canceled field movement or tracking errors invalidate the field session;
  resetPose at a verified physical pose before commanding another movement.
- The 0.3-degree turn-tolerance patch is included for individual movement Blocks.
  Joined-sequence motion retains its existing tuning to limit changes.
- driveTo uses a direct segment, with existing motion safety checks. No collision
  avoidance, legal field-boundary checks, deadline planner, shooting model or AprilTag
  corrections are implemented in this release. Choose safe coordinates manually.
- moveToPose checks the final estimated position within 1.5 inches and heading
  within 0.3 degrees; it does not automatically retry after a failed check.
- Existing translation tolerance is controller-axis based, not a guaranteed radial error.

VALIDATION
Six changed files compiled using the archived SDK and TeamCode class signatures plus
minimal Road Runner API stubs. A Java geometry harness passed 21 assertions covering
nonzero origin/heading, sequence transforms, wrapping, invalid input, and 360-degree
turn accumulation. This is not a complete Gradle build, actual Road Runner runtime
validation or a physical test. Verify all six files together in Android Studio.
