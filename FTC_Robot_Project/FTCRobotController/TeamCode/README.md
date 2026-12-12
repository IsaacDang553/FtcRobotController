# TeamCode | Flywheel, transfer and timed autonomous

## Install and run

1. Extract the ZIP and merge its single `TeamCode` folder into your FTC Android Studio project, beside `FtcRobotController` and `settings.gradle`. This module uses FTC SDK 12.0.0. Sync Gradle, build and install on the Robot Controller, then refresh the Blocks editor.
2. In your existing autonomous, call **Java Classes → ShooterAuto → feedUntilPark** once after START. The default inputs, in order, are `"transfer", "testmotor1", 2250, 50, 1, 0`. If the robot does something else first, pass seconds elapsed since START in the last socket. The intake runs at 0.17 and the forward transfer can use up to full power.
3. At 24.5 seconds the block stops the transfer, intake and flywheel. Put your existing parking blocks immediately afterward inside **if opModeIsActive**. To start a new Blocks program instead, upload the included starter in the Blocks editor and add your team's route in its empty parking slot. [Importable Blocks file](blocks/ContinuousFeedAuto.blk) · [Autonomous setup](README_CONTINUOUS_AUTO.md)

For your Expansion Hub, use **I2C port 1** if free. In the active robot configuration, add the **goBILDA Pinpoint Odometry Computer** on that same Expansion Hub bus and name it `pinpoint`. The code looks it up by name. [Pod orientation and diagnostics](README_PINPOINT.md) · [REV Expansion Hub ports](https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics)

## Which PIDF values does launch1 use?

`launch1` runs in `RUN_USING_ENCODER`. The source sets `USE_CUSTOM_FLYWHEEL_PIDF = false`. The four custom values are all `0.0`, and the program skips writing them. The active P, I, D and F come from the Hub for that motor port and run mode. TeamCode sends a velocity request in ticks per second. The Hub reads the encoder and adjusts motor output to track that request. [Flywheel settings](src/main/java/org/firstinspires/ftc/teamcode/advanced/AdvancedSettings.java) · [FIRST's PIDF reference](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)

| Gain | What it does on this flywheel |
| --- | --- |
| P · proportional | Adds drive in proportion to the current speed error. A larger drop calls for a larger immediate correction. |
| I · integral | Accumulates error across time. If the wheel stays a little slow under load, this term can build up the missing drive. |
| D · derivative | Responds to how quickly error changes. As the wheel recovers, this term can damp the approach to the requested speed. |
| F · feedforward | Supplies baseline drive for the requested velocity before any speed error develops. |

**Read the four numbers on your robot.** In Blocks, set a variable to `launch1.getPIDFCoefficients(RUN_USING_ENCODER)` and display its P, I, D and F in telemetry. You can read them with the wheel stationary. For a saved record, run **Advanced - Flywheel RPM Test**. Start with the left bumper released, hold it for a spin-up, then release it. Open the resulting row in `FIRST/data/FlywheelTuning.csv` and read `pid_p`, `pid_i`, `pid_d` and `pid_f`.

## What happens at 2250 RPM with tolerance 50?

| Stage | How the program makes the decision |
| --- | --- |
| Spin-up | From rest the Blocks controller can briefly request 3937.5 RPM (1.75 × target). It ends this boost by 1800 measured RPM or 0.60 seconds, whichever comes first, and can end it earlier on a fast rise. The selected shot speed stays at 2250. |
| First feed | The transfer waits for five fresh, in-band encoder samples spanning at least 80 ms and a settled flywheel. The ready band includes **2200–2300 RPM**. |
| During a ball | Once settled, two readings below 2187.5 RPM can trigger extra flywheel drive. The boost tapers as speed rebounds and expires within 220 ms. A separate, slower correction handles sustained speed error, with a limit of ±270 RPM on the velocity command. |
| Brief dip | At **2170 RPM**, the wheel is 30 RPM below the ready band. If already feeding, the transfer can ease power and keep moving when the estimated return to 2200 fits within the remaining **120 ms**. The estimate uses the velocity command and the measured rise from the lowest RPM in the dip. |
| Pause and resume | Below **2100 RPM**, above **2300 RPM**, on stale feedback or when recovery falls behind, the transfer pauses. Fresh, settled RPM is required to resume. The match timer keeps running. |

The encoder scale in this module is **28 ticks per flywheel revolution**, so 2250 RPM corresponds to 1050 ticks/s. The RPM display and the feed decision use the same scale. A different encoder or gear ratio changes the relationship to physical wheel speed. The transfer motor receives a power command based on the flywheel's feedback. The Driver Station can therefore show flywheel **WAIT** while the transfer finishes an allowed brief dip. [Flywheel controller](src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelShooter.java) · [Transfer prediction](src/main/java/org/firstinspires/ftc/teamcode/advanced/PredictiveFeed.java)

## Toggle the transfer in TeleOp Blocks

Example using the right bumper while your flywheel RPM hold is active. Read the button once per loop. Each new press switches the transfer on or off, and releasing it leaves the selection in place.

```text
after START:
    set feedEnabled to false
    set wasDown to gamepad1.right_bumper

inside your existing TeleOp loop:
    set down to gamepad1.right_bumper
    if down AND NOT wasDown:
        set feedEnabled to NOT feedEnabled
    set wasDown to down
    if feedEnabled:
        call Transfer.powerPredictive("transfer", 1)
    else:
        call Transfer.stop()
```

For a separate flywheel button, call `RPM.updateFlywheelToggle(2250, toggleButton, stopButton)` each loop. It detects a new press internally and uses the configured default tolerance. The timed autonomous handles the transfer automatically.
