# Elapsed-time autonomous shooting and parking

Updated December 4, 2026. This uses your existing Blocks program and one
ElapsedTime object. It does not create another Driver Station OpMode.

## Hardware and timing

- launch1: flywheel, controlled through RPM blocks at 2250 RPM.
- testmotor1: intake. Keep the native green motor Power block for this device.
- transfer: continuous-rotation transfer servo. Use Servos blocks for it.
- Allowed Extra RPM: 50, matching your screenshot. Effective ready range is
  2200 to 2300 RPM, with a steady interval required before feeding.

| Time since START | Intake testmotor1 | Transfer | Shake |
|---|---|---|---|
| 0 to 20 s | 0.17 | +1 only while RPM is steadily ready | Off |
| 20 to 21.5 s | 0 | -1, independent of RPM, for reverse clearing | Off |
| 21.5 to 24.5 s | 0.17 | +1 only while RPM is steadily ready | Start once, total budget 3 s |
| From 24.5 s | 0 | 0 | Stop; execute your existing parking steps |

There is no fixed five-second spin-up delay. Start the RPM hold and the
RPM-gated transfer request together. The transfer starts as soon as actual
RPM has stayed inside the ready band for the configured interval, currently
0.22 seconds across fresh samples. It pauses on a measured out-of-band
reading and resumes after settling. The intake can run during spin-up.

The reverse stage is shortened to 1.5 seconds so the final forward feeding
and shake both begin at your selected 21.5-second mark. Feeding continues
through the final 3-second window. The timer continues running during RPM
pauses; a speed dip does not push parking later.

## Arrange the Blocks

Keep your existing initialization/direction settings. Use Autonomous as the
OpMode type. Create a Boolean variable hasShaken and a Number variable t.
This is block-order pseudocode; select the actual named blocks in the editor:

    set myElapsedTime to new ElapsedTime
    set hasShaken to false

    waitForStart
    call ElapsedTime.reset with timer myElapsedTime
    RPM.holdFlywheelRpm(2250, 50)

    repeat while opModeIsActive AND ElapsedTime.Seconds(myElapsedTime) < 24.5
        set t to ElapsedTime.Seconds(myElapsedTime)

        if t < 20
            set testmotor1.Power to 0.17
            Servos.powerReady("transfer", 1)

        else if t < 21.5
            set testmotor1.Power to 0
            Servos.power("transfer", -1)

        else
            set testmotor1.Power to 0.17
            Servos.powerReady("transfer", 1)
            if NOT hasShaken
                set hasShaken to true
                Shake.startTimed(90, 0.20, 0.30, 3)

        RPM.showRpm()
        sleep(10)

    Servos.stopAll()
    set testmotor1.Power to 0
    RPM.setFlywheelRpm(0)
    Shake.stop()

    [your existing parking blocks, while opModeIsActive]

Place the cleanup blocks after the repeat, outside its body. Do not add the
old 25.5-second waiting section before parking. Keep only this one timer
reset immediately after waitForStart; all thresholds are cumulative from
that reset. The native intake block keeps the hardware name testmotor1.

Servos.powerReady is a statement: it plugs into the stack. Its internal
monitor keeps checking readiness even between loop iterations. Use
Servos.power for reverse clearing so that it can withdraw a ball even while
RPM is recovering. Replace the native green transfer.Power blocks with these
Servos calls; competing writers on the same servo would bypass the gate.
Do not write launch1 power or velocity directly while the RPM hold is active.
The hold continues in the background, so it only needs one initial call.

The hasShaken Boolean prevents starting a new shake every loop iteration.
Set it true before calling startTimed. Use startTimed, not run, in this timed
loop so the loop can keep enforcing its 24.5-second cutoff.

## Timed shake and keeping aim

Shake.startTimed inputs are axis, maximum wheel power, nominal sway each
side in inches, and total time budget in seconds. Use 90 degrees for
left/right, or 0 for forward/backward. The example uses 20% power and a
0.30-inch target each side. Existing power, pose and heading limits apply.

The 3-second budget includes hardware preparation and recentering. Up to the
last 0.8 seconds are reserved for returning near the starting pose. The shake
may finish earlier after recentering or stop on a guard; the transfer still
has the whole final feed window until 24.5 seconds. Cycles are not inferred
from a fixed duration, and no shot/ball-count sensor is assumed present.

The shake never extends the main Blocks timer intentionally. At 24.5 seconds,
stop feeding, stop intake and launcher drive, then release the shake and
continue with your existing parking movement. The main loop and hardware
calls are sampled software control, so these are nominal time boundaries.

After a shake completes, stops or faults, it restores the drivetrain's prior
direction, run mode and zero-power settings with motor power left at zero.
This preserves the native motor direction settings shown at the top of your
Blocks program. An already completed shake does not keep writing to drive
motors during later native Blocks parking actions.

If parking actually takes 3.5 to 5 seconds, a 24.5-second departure puts the
finish at approximately 28 to 29.5 seconds from START. Verify the full
sequence physically; nominal timing alone does not measure parking success,
camera visibility, or whether every ball was launched. Optional telemetry
values are Servos.status("transfer") and Shake.status().

## Install and validation

Use the updated complete FTC_TeamCode_Replacement.zip, build/install the
Robot Controller app, and refresh Blocks. Java Classes > Shake now includes
startTimed. Existing block names and inputs are retained. All 79 Java
sources compile against the available FTC SDK 12 dependencies. Tests cover
timed deadlines, reserved recentering, bounded motion, native motor-setting
restoration, and concurrent RPM/servo control. Full Android Gradle APK
deployment and the physical routine still need testing on your computer/robot.

The latest RPM Blocks correction is described in README_RPM_Hold_Fix.md.
It keeps the timed layout and block signatures used here.
