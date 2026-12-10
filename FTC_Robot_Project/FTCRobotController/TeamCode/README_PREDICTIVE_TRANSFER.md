# Current adaptive transfer release

The same powerPredictive call now adapts to slow recoveries. ShooterAuto.feedUntilPark combines it with the intake, deadline and cleanup. [Current autonomous setup](README_CONTINUOUS_AUTO.md)

---

# Smoother transfer feeding with recovery prediction

December 8, 2026. Tuned around your reported 2150-2200 RPM dips with a
2250 RPM target and a selected tolerance of 50. This complete TeamCode module
retains motor transfer support, fast flywheel response, Pinpoint and diagnostics.

## Install and change the Blocks

Copy the included complete TeamCode folder into your existing FTC project root,
replacing matching files. Do not create TeamCode/TeamCode. Sync Gradle, build,
install on the Hub, then refresh/reopen Blocks. The new block is under
Java Classes > Transfer > powerPredictive.

Use RPM.holdFlywheelRpm(2250, 50) once after START, and call
**Transfer.powerPredictive("transfer", 1)** throughout the shooting window.
Use the actual configured motor name if different from transfer.

**Remove the outer IF RPM.flywheelReady / ELSE transfer power 0.** That IF
would force the old immediate stops and repeatedly clear the predictive feed
state. The new block handles startup, prediction, power reduction and pauses
internally. Repeating the same predictive call preserves its state.

Do not also write native transfer motor Power during the shooting window.
Keep your existing direction initialization and native intake motor commands.
Use Transfer.stop() at the cutoff; it stops the same motor and clears prediction.
Installing Java does not edit the saved Blocks program on the Hub.

## What changed

- Startup still waits for raw RPM in the selected band, five fresh samples,
  the normal controller READY state and the 0.08-second steady interval.
- Once armed, the transfer can remain moving through a short underspeed dip
  when RPM trend/response estimates predict recovery within the remaining
  allowance. It eases motor power rather than switching directly off.
- Transfer power rises back toward your requested maximum after recovery.
  The normal RPM hold still controls the flywheel continuously.
- The flywheel recovery boost now detects smaller confirmed drops: at
  2250 / 50 it can react after two separated readings more than 62.5 RPM low,
  rather than requiring a drop greater than 112.5 RPM.
- Strict Transfer.powerReady remains available for comparison. The new
  behavior is selected by calling Transfer.powerPredictive.

The predictor estimates response from recent encoder movement and the internal
flywheel velocity request. Its response estimate starts at 0.08 seconds and
adapts only during suitable rising-speed samples, within bounded limits.
This is an estimate, not a ball-arrival sensor or a guarantee of shot accuracy.

## Selected tolerance and brief-dip limits

| At target 2250 and selected tolerance 50 | Behavior |
| --- | --- |
| 2200-2300 RPM | Desired band; strict READY still uses this range |
| 2100 to below 2200 RPM | Reduced-power feed may continue briefly if recovery is predicted |
| Below 2100 RPM | Pause and wait for steady recovery |
| Above 2300 RPM | Pause; no overspeed grace |
| No measured improvement, continued falling RPM or invalid/stale feedback | Pause/stop |
| Underspeed carry reaches 0.12 seconds | Pause until steady recovery |

The typical dips you reported are inside this bounded allowance. The motor
usually runs at 45-100% of the requested maximum while predictive feeding
is allowed. Actual motor movement still depends on load and friction.

The selected tolerance remains the desired shot band. Prediction explicitly
allows brief feeding outside it, as requested; it cannot promise every shot
occurs within +/-50. Raw telemetry is never changed to make a dip look READY.
RPM.showRpm can therefore show WAIT during an authorized short carry.
Use Transfer.status() to see predictive feeding/pausing reasons.

With another selected tolerance, the dip depth allowance is three times that
tolerance, capped at 15% of target RPM. A target/tolerance/source change clears
the old arming and prediction state. A single noisy lower-edge crossing cannot
restart the brief-dip budget indefinitely.

AdvancedSettings contains the bounded tuning values:

| Setting | Default |
| --- | --- |
| TRANSFER_PREDICTION_SECONDS | 0.12 |
| TRANSFER_MAX_DIP_SECONDS | 0.12 |
| TRANSFER_DIP_TOLERANCES | 3.0 |

The monitor runs at a nominal 20 ms delay plus hardware-call time. The limits
are enforced on sampled updates, not by a hard real-time hardware cutoff.
OFF, invalid encoder, current/timeout faults and OpMode STOP remain active.

## Your timed autonomous, without reverse clearing

Use your existing timer, native intake and parking blocks. The transfer runs under RPM prediction until the 24.5-second cutoff. Cleanup and parking follow the timed repeat.

```text
set myElapsedTime to new ElapsedTime

waitForStart
ElapsedTime.reset(myElapsedTime)
RPM.holdFlywheelRpm(2250, 50)

REPEAT WHILE opModeIsActive AND ElapsedTime.Seconds(myElapsedTime) < 24.5
    set testmotor1.Power to 0.17
    Transfer.powerPredictive("transfer", 1)

    RPM.showRpm()
    sleep 10 milliseconds

Transfer.stop()
Servos.stopAll()
set testmotor1.Power to 0
RPM.setFlywheelRpm(0)

[your existing parking blocks]
```

Put cleanup and parking outside the repeat. Reset the timer only once at
START. The 24.5-second cutoff uses elapsed match time throughout RPM pauses.

## Verification and next robot check

All 80 production Java sources compile together for Java 8 against the available
FTC SDK 12.0.0, Road Runner and Dashboard classes. Ten offline suites cover
predictive feed, motor transfer, flywheel response/trim, Blocks, servo/transfer,
shake, telemetry and Pinpoint.

A synthetic 2250-RPM trace with repeated short 100-RPM dips kept predictive
motor power above zero for the modeled feed window; strict readiness was true
for about 63% of that window. Eighteen additional shallow-dip/noise/response
traces stayed moving for over 95% of their modeled windows. These are input
trace/controller tests, not measured ball throughput or physical shot accuracy.

Integration checks use the actual exported block with fake DC hardware. Tests
also cover cold-start inhibition, deep drops, overspeed, lack of recovery,
non-renewable dip budgets, stale feedback, selected-range changes, timed stop
and OFF. The older strict-feed tests remain in the release checks.

No full Android APK build or physical robot test was performed here. After
building/installing, try a short shooting sequence with your existing 2250/50
settings. Observe actual RPM, Transfer.status(), motor movement and shot
consistency before relying on the full autonomous timing.
