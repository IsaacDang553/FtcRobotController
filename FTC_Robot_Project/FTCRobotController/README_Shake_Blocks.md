# Quick bounded shake for the last ball

Updated December 4, 2026.

Use this at the shooting position. The launcher RPM controller and the
RPM-gated transfer keep working while the chassis rocks. Each swing reverses
the requested motor direction as soon as its odometry target is reached.
There is no waypoint pause between swings. The final return uses feedback
and braking to settle near the starting pose.

## Install and inputs

Replace/copy all four Java files from Shake_Blocks_Update.zip into their
matching TeamCode paths. Or use the updated complete TeamCode folder.
Build/install in Android Studio, refresh Blocks, and open Java Classes > Shake.
No new Driver Station OpModes or Gradle changes are included.

| Input | Meaning | Start here |
|---|---|---|
| Axis (degrees) | Robot-relative axis at the start: 0 = forward/back, 90 = left/right. Other finite angles also work. | 90 |
| Power | Maximum wheel command, including heading correction. Must be greater than 0 and no more than 0.35. Invalid values are rejected and stop an existing shake. | 0.20 |
| Sway each side (inches) | Nominal target offset to each side of the starting center, from 0.20 to 0.75 inches. This is not the full side-to-side span. | 0.30 |
| Cycles | From 1 to 6. One cycle visits one side, the opposite side, then returns to center. | 1 |

0.30 inches each side means a nominal 0.60-inch full span. The reference is
the robot pose tracked by the two-pod localizer, not the edge of a wheel.
The fork end remains the forward direction, as in your other drive blocks.
Start with one cycle for a brief burst; increase power or cycles only after
checking the physical motion. If power is too low to move the chassis, the
controller gives up promptly instead of waiting through a long routine.

The 35% upper power limit applies specifically to this small shake feature.
It is explicit in the block label and validation; your ordinary movement
blocks keep their existing power range.

## Blocks

For your elapsed-time shooting routine, use README_Timed_Auto.md. It starts
the final feed/shake window at 21.5 seconds and parking at 24.5 seconds.


| Block | Use |
|---|---|
| Shake.run(axis, power, sway, cycles) | A waiting statement block. Run the shake, recenter, then continue. Other subsystem monitors continue in the background. |
| Shake.start(axis, power, sway, cycles) | Start the same bounded shake and immediately execute the next block, such as a waiting transfer pulse. |
| Shake.active() | Boolean: shaking or recentering is still running. Fits IF/WHILE. |
| Shake.ok() | Boolean: all requested cycles completed and the final measured pose settled near the start. A guard stop, timeout, or interruption is false. |
| Shake.startTimed(axis, power, sway, totalSeconds) | Start a nonblocking timed shake. The 1-to-3-second total budget includes setup and up to 0.8 seconds reserved for recentering. |
| Shake.stop() | Cut drive power and cancel the action. It does not attempt another recenter after an explicit stop. |
| Shake.status() | Text: progress, completion, or the reason for stopping. Connect to telemetry. |

## Simple autonomous order for the last-ball stage

The following is block order, with your actual configured CR-servo name in
place of the example "transfer":

    RPM.holdFlywheelRpm(2250, 30)
    IF RPM.waitForFlywheel(3)
        Servos.powerReady("transfer", 0.5)
        Shake.run(90, 0.20, 0.30, 1)
        Servos.stop("transfer")

    telemetry.addData("Shake", Shake.status())
    RPM.showRpm()

Use axis 0 for forward/backward agitation. The transfer still waits/pauses
whenever the measured RPM is not steadily ready. Shake does not override
that condition or change the selected RPM. The selected flywheel target
remains held after shaking; set RPM to 0 when your full shooting routine ends.
Servo direction, power, and time still require calibration on your feeder.

For a bounded feed pulse, use this order instead:

    Shake.start(90, 0.20, 0.30, 1)
    Servos.pulse("transfer", 0.5, 300, 2500, true)
    WHILE opModeIsActive AND Shake.active()
        sleep(10)
    Shake.stop()

Start the flywheel and obtain readiness before this section. The WHILE lets
any remaining recenter finish after the feed pulse. The shake's own monitor
has deadlines, so a stalled shake will not loop indefinitely. Servos.ok and
Shake.ok report their own control completion; neither detects a ball launch.

## Keeping the hive in view

The controller uses the tested two-pod localizer and IMU. It holds the starting
heading and applies a small correction for motion away from the shake axis.
It cuts drive power on any sampled heading change greater than 3 degrees,
radial displacement greater than the selected sway plus 0.30 inches, or
off-axis displacement greater than 0.30 inches. For the 0.30-inch example,
the radial stop threshold is 0.60 inches from the starting pose.

These are measured abort thresholds, not guarantees against further motion
from inertia or wheel slip after power is cut. The block does not add a camera
detector or know the target's margin from the edge of the image. Confirm that
the hive stays visible with your mounted webcam during the first short trial.
Odometry error also limits how accurately it can judge its physical position.

Pose feedback is serviced with a nominal 10 ms monitor delay. A gap greater
than 150 ms or invalid pose/velocity stops the action. Each swing has a 0.65 s
deadline; the shaking portion has a 3 s limit. On a swing/overall timeout it
attempts a bounded return and reports failure. Final recenter has a 1.2 s
deadline. Successful completion requires measured position within 0.15 inches
and heading within 0.8 degrees, plus low measured speed, for 80 ms. This final
settle is the only deliberate settling interval in the shake.

Stop, next-OpMode initialization, a position/heading limit, or a hardware/pose
error cuts drive power. Explicit stop and guard failures do not initiate an
additional drive maneuver. Use the status text to distinguish those cases.
Physical motor velocity must cross zero at every reversal; direct power
reversal cannot make the chassis change velocity instantaneously.

This action owns the drivetrain. Your normal OdometryBlocks and
OdometrySequenceBlocks now stop an unfinished background shake before using
the same motors. Avoid running another drive/aim controller or native drive
motor power blocks concurrently with Shake. Flywheel and servo controls use
different outputs and can run alongside it.

The current implementation captures the native drive motor directions, run
modes and zero-power behavior before each shake. It restores them when
finished/stopped/faulted, leaving wheel power at zero. Completed actions
release the hardware so their idle monitor cannot overwrite native parking
blocks. Prior nonzero motor power is never restored.

## Validation

All 78 TeamCode Java files compiled with Java 8 settings against the available
FTC SDK 12 dependencies. The SDK Blocks filter discovered all seven Shake
exports. Simulations cover forward/back, left/right, diagonal and wrapped
angles; output limits; continuous reversals; recentering; stale/invalid pose;
position/heading stops; timeouts; background operation; OpMode cleanup; and
handoff to the regular odometry blocks. An integration check runs the real
RPM/servo controllers with fake hardware while the waiting shake block runs.

The existing generic servo and Transfer compatibility checks also passed.
These are offline controller tests, not measured shot or camera performance.
A full Android Gradle APK build was not run because this workspace has no
Android SDK. Build/deploy in Android Studio and check the first small shake
on the robot before using it to feed a ball into the launcher.
