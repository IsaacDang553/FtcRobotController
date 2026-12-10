# Continuous feed in the timed Blocks autonomous

Install either the full FTC project or its matching TeamCode module. In Android Studio, build and install TeamCode on the Robot Controller, then refresh the Blocks editor. The full project opens from the folder containing `settings.gradle`. For an existing project, merge the supplied TeamCode folder at the project root.

## Use your existing auto

Keep your hardware direction setup. Replace the shooting loop and its cleanup with **Java Classes → ShooterAuto → feedUntilPark**. Place it once in front of your existing parking blocks.

```text
waitForStart
ShooterAuto.feedUntilPark("transfer", "testmotor1", 2250, 50, 1, 0)
IF opModeIsActive
    [your existing parking blocks]
```

The last input is seconds since START. Use 0 when this is the first action after START. If earlier actions take time, reset your existing ElapsedTime timer at START and plug its Seconds value into the last socket. For example, entering at 4.0 seconds gives this stage 20.5 seconds. The stage controls the flywheel, intake and transfer until it returns.

To start from an importable Blocks file, upload `blocks/ContinuousFeedAuto.blk` in the Blocks editor. It contains this stack and a parking IF with space for your team's route. Add any direction initialization that your saved auto runs before START. The separate Blocks file and the copy in the module are identical.

| Block input | Team setting |
| --- | --- |
| Transfer name | `transfer`, the DC transfer motor. A configured continuous-rotation servo also works in this socket. |
| Intake name | `testmotor1`, a separate output run at 0.17 forward power. |
| Target RPM | 2250 on the encoder-equipped `launch1` wheel. |
| Tolerance RPM | 50. Plug in your existing tolerance variable to change the band. |
| Maximum transfer power | 1. The controller can reduce it while the wheel recovers. |
| Seconds since START | 0 immediately after START, or your timer's current seconds. |

On a DC output the powered-device controller uses RUN_WITHOUT_ENCODER and BRAKE, and preserves the initialized motor direction. The transfer and intake must have distinct physical outputs. The RPM block and the autonomous block use the same encoder scale and tolerance logic.

## What the robot does

| Match time | Action |
| --- | --- |
| Start of stage | Begin the 2250 RPM hold and run intake at 0.17. The transfer waits for five fresh samples and at least 80 ms of settled RPM. |
| During feed | Run the transfer forward at up to the selected power. The background controller samples the wheel while the Blocks routine is busy. |
| 24.5 seconds | Stop the transfer, intake and flywheel, then return to your existing parking blocks. The background monitors also check the same cutoff. |

The match clock keeps running during RPM pauses. Driver Station STOP or a lost/faulted hold shuts down feeding. Timing depends on Hub scheduling and hardware calls.

## How the controller handles a dip

At 2250 ±50 RPM the desired band is 2200–2300 RPM. During a brief underspeed dip the transfer can stay powered if the wheel is predicted to re-enter that band within the remaining 120 ms allowance. Below 2100 RPM or above 2300 RPM it pauses immediately on the sampled reading. A continued fall, insufficient measured progress, an expired deadline or stale feedback also causes a pause. After a pause the wheel must settle again.

The forecast starts with the wheel's measured response to its velocity command. As RPM rebounds, the controller measures how fast it is climbing from the lowest reading of this dip. For example, a wheel that enters a dip at 2192, bottoms at 2156 and is back at 2184 has regained 28 RPM. That rebound informs the time remaining to 2200. A strong command with little measured acceleration loses permission to feed.

A slow recovery trims the next feed's power ceiling. Sustained centered RPM gradually restores full power. The velocity controller also tapers its temporary recovery boost as a measured rebound approaches the target. All learning lasts for the current hold. A stop, a new target or a change in selected tolerance starts fresh.

The autonomous block displays raw RPM, strict READY/WAIT, and transfer status. After a dip, status shows its low RPM, the estimate made at entry, and the measured time to re-enter the band or the reason it paused. **Pace** is a percentage of the selected maximum. It describes the command and can differ from the physical speed of a loaded transfer. The same adaptive control is available to your TeleOp toggle through `Transfer.powerPredictive("transfer", 1)`.

## Verification

The 81 TeamCode Java sources compile against FTC SDK 12.0.0 and the project's Road Runner and Dashboard dependencies. Twelve offline suites exercise the exported Blocks methods, the encoder and current fault paths, toggle/rearm behavior, both transfer device types, and the timed handoff. A timed test crosses 21.5 seconds at steady RPM and verifies that feeding continues and the chassis receives zero drive commands through the handoff. The cutoff test deliberately holds the foreground telemetry call open while the background monitors switch off intake, transfer and wheel.

A paired simulation included flywheel load, encoder noise, motor response lag and transfer motion. The figures below are the means for 69 held-out scenarios in which the preceding program's minimum RPM fell in the team's reported 2150–2200 range. Both versions used the same scenarios. Measurements cover seconds 2 through 24.5.

| Simulated measure | Previous predictive controller | This controller |
| --- | ---: | ---: |
| Time with positive transfer power | 88.3% | 98.6% |
| Full transfer pauses per run | 15.5 | 1.9 |
| Time inside the selected RPM band | 86.2% | 87.5% |

Across the full 144-case held-out set, including heavier loads, average full pauses fell from 30.6 to 17.4 and average modeled game-piece contacts fell from 54.0 to 51.8. Continuous power and physical throughput measure different things. Use the Driver Station's last dip and recovery time, along with actual pieces fed and scored, to check the tradeoff on your mechanism.

The Gradle wrapper download was unavailable in the validation environment. APK installation, import on a live Hub and field performance still need a robot run.
