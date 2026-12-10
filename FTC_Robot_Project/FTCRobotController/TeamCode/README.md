# TeamCode | Flywheel, transfer and timed autonomous

## Install and run

1. Extract the ZIP and merge its single `TeamCode` folder into your FTC Android Studio project, beside `FtcRobotController` and `settings.gradle`. This module uses FTC SDK 12.0.0. Sync Gradle, build and install on the Robot Controller, then refresh the Blocks editor.
2. In your existing autonomous, call **Java Classes → ShooterAuto → feedUntilPark** once after START. The default inputs, in order, are `"transfer", "testmotor1", 2250, 50, 1, 0`. If the robot does something else first, pass seconds elapsed since START in the last socket. The intake runs at 0.17 and the forward transfer can use up to full power.
3. At 24.5 seconds the block stops the transfer, intake and flywheel. Put your existing parking blocks immediately afterward inside **if opModeIsActive**. To start a new Blocks program instead, upload the included starter in the Blocks editor and add your team's route in its empty parking slot. [Importable Blocks file](blocks/ContinuousFeedAuto.blk) · [Autonomous setup](README_CONTINUOUS_AUTO.md)

For your Expansion Hub, use **I2C port 1** if free. In the active robot configuration, add the **goBILDA Pinpoint Odometry Computer** on that same Expansion Hub bus and name it `pinpoint`. The code looks it up by name. [Pod orientation and diagnostics](README_PINPOINT.md) · [REV Expansion Hub ports](https://docs.revrobotics.com/duo-control/control-system-overview/expansion-hub-basics)

## Which PIDF values does launch1 use?

The flywheel uses **P = 10, I = 0, D = 0, F = 13**. With `USE_CUSTOM_FLYWHEEL_PIDF = true`, the shooter sets `launch1` to `RUN_USING_ENCODER`, writes these four values to its motor port, and reads them back. The Blocks RPM controls and the timed autonomous share this setup. [Flywheel settings](src/main/java/org/firstinspires/ftc/teamcode/advanced/AdvancedSettings.java)

| Gain | Value | What it does on this flywheel |
| --- | ---: | --- |
| P · proportional | 10 | Corrects the difference between commanded and measured speed. A larger drop calls for a larger immediate correction. |
| I · integral | 0 | Disables the Hub's accumulated-error correction. TeamCode still adjusts its velocity request for sustained speed error. |
| D · derivative | 0 | Disables the Hub's correction for rate of change of error. TeamCode still uses the RPM trend to predict recovery. |
| F · feedforward | 13 | Supplies baseline drive in proportion to the velocity request, even when the measured speed matches it. |

**Verify on the robot.** After installing this build, start your flywheel RPM hold in Blocks. In the same OpMode, display the P, I, D and F returned by `launch1.getPIDFCoefficients(RUN_USING_ENCODER)`. Expect **10, 0, 0, 13**. For a saved reading, run **Advanced - Flywheel RPM Test**, start with the left bumper released, hold it for a spin-up, then release it. The trial row in `FIRST/data/FlywheelTuning.csv` records `pid_p`, `pid_i`, `pid_d` and `pid_f`. [FIRST's PIDF readback example](https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html)

## What happens at 2250 RPM with tolerance 50?

| Stage | How the program makes the decision |
| --- | --- |
| Spin-up | From rest the controller initially requests up to 3262.5 RPM (1.45 × target). It tapers the request using measured speed and acceleration. Startup assist ends by 1912.5 measured RPM or at 0.60 seconds, whichever comes first. During a fast measured rise near the target, a 100 ms projection can briefly lower the drive request before the upper band is crossed. Falling RPM releases this correction. During a slow approach, startup trim corrects persistent underspeed faster. The selected shot speed stays at 2250. |
| First feed | The transfer waits for five fresh, in-band encoder samples spanning at least 80 ms and a settled flywheel. The ready band includes **2200–2300 RPM**. |
| During a ball | Once settled, two readings below 2187.5 RPM can trigger extra flywheel drive. The boost tapers as speed rebounds and expires within 220 ms. A separate, slower correction handles sustained speed error, with a limit of ±270 RPM on the velocity command. |
| Brief dip | At **2170 RPM**, the wheel is 30 RPM below the ready band. If already feeding, the transfer can ease power and keep moving when the estimated return to 2200 fits within the remaining **120 ms**. The estimate uses the velocity command and the measured rise from the lowest RPM in the dip. |
| Overspeed | Two fresh high readings at least 20 ms apart can reduce the positive velocity request. The controller tapers the reduction when RPM is already falling and releases it at the upper edge of the ready band. |
| Pause and resume | Below **2100 RPM**, above **2300 RPM**, on stale feedback or when recovery falls behind, the transfer pauses. Fresh, settled RPM is required to resume. The match timer keeps running. |

The encoder scale in this module is **28 ticks per flywheel revolution**, so 2250 RPM corresponds to 1050 ticks/s. The RPM display and the feed decision use the same scale. A different encoder or gear ratio changes the relationship to physical wheel speed. The transfer motor receives a power command based on the flywheel's feedback. The Driver Station can therefore show flywheel **WAIT** while the transfer finishes an allowed brief dip. [Flywheel controller](src/main/java/org/firstinspires/ftc/teamcode/advanced/FlywheelShooter.java) · [Transfer prediction](src/main/java/org/firstinspires/ftc/teamcode/advanced/PredictiveFeed.java)

## Measuring spin-up on this robot

Use **Advanced - Flywheel RPM Test** at 2250 RPM and ±50. Leave the RB fixed recovery assist off to use the same velocity profile as Blocks. After INIT the test displays the gains read back from the Hub. From a stopped wheel hold LB until READY, then release it. Repeat for five cold starts at similar battery voltage. Read **Startup sample** for measured RPM, commanded RPM and battery voltage at one second. **Startup result** retains the first in-band time, settled READY time, peak RPM and trial outcome after release. Compare the median `spin_up_s` alongside `peak_measured_rpm` and `min_battery_v` in the CSV. These gains are a starting point for your wheel. If a tuning change improves first crossing but delays settled READY, keep the setting with the shorter settled time.

The only hardware inputs needed for velocity control are the configured encoder-equipped motor named `launch1` and the effective ticks per flywheel revolution. Verify the selected motor type, encoder cable, and drive ratio. The code selects velocity mode and sets the gains automatically.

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
