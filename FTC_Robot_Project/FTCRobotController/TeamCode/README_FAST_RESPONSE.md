# Faster flywheel startup and shot recovery

December 8, 2026. This complete TeamCode module includes the configured
Pinpoint V2 files, all diagnostics and the matching four RPM controller files.

## Install

Copy the entire included TeamCode folder into your existing FTC project root,
beside settings.gradle. Merge folders and replace matching files; do not create
TeamCode/TeamCode. Sync Gradle, rebuild and install the TeamCode app on the Hub.
Use the complete project archive if you also need the root build files.

Keep the existing RPM Blocks and inputs, such as RPM.holdFlywheelRpm(2250, 50).
The fast profile applies to the shared RPM Blocks session. Existing standalone
Java tester controls remain available for their separate comparison workflow.
Transfer motor support is described in README_MOTOR_AUTONOMOUS.md. The source package does not
contain your Hub's saved Blocks programs or active hardware configuration.

## Changes

| Behavior | Previous profile | New profile |
| --- | --- | --- |
| Cold-start internal velocity request | Up to 150% of selected RPM | Up to 175%, capped by configured maximum |
| After a confirmed shot-like RPM drop | Normal native speed regulation and bias trim | A short boost that ends on measured/predicted recovery |
| Continuous in-band READY wait for RPM Blocks | 0.12 seconds | 0.08 seconds |
| Nominal background monitor delay | 25 ms | 20 ms |
| Persistent RPM error correction | 2.0 gain per second, at most 500 RPM/s | 3.0 gain per second, at most 800 RPM/s with a target-relative cap |

At a selected 2250 RPM, the initial internal velocity request can be 3937.5 RPM.
This requests stronger acceleration; the logical shooting target remains
2250 RPM. Startup assist ends at 80% measured target, predicted approach or
0.6 seconds, whichever comes first. It does not restart after every ball.

The separate recovery boost arms after steady, in-band readings. Two separated
low readings must confirm a drop larger than max(1.5 times the selected
tolerance, 5% of selected RPM). The temporary addition is capped at 30% of
selected RPM above the normal corrected command and always respects the
configured maximum. It ends after at most 0.22 seconds, or sooner when measured
or predicted speed approaches the shooting target. The temporary addition is
not learned as a permanent offset. Another pulse requires steady recovery.

For 2250 / 50, READY still requires raw measured RPM within 2200-2300. A boost
cannot grant READY by itself. The existing gated-feed path still requires five
fresh samples spanning the settling interval and closes on an out-of-band
sample. Direct native motor Power blocks follow your own Blocks logic.

Stop, invalid encoder, stale-feedback recovery cancellation and existing
sustained-current/timeout behavior remain active. The configured maximum RPM
is retained. Physical acceleration depends on the motor, gearing, battery,
flywheel inertia and ball loading.

## Configuration

AdvancedSettings.BLOCKS_FLYWHEEL_FAST_RESPONSE defaults to true.
AdvancedSettings.BLOCKS_RPM_SETTLE_SECONDS defaults to 0.08.
The existing AUTO_TRIM and SPINUP_ASSIST settings remain enabled.
Disable FAST_RESPONSE and restore settling to 0.12 to compare the prior RPM
profile. Rebuild/install after editing source settings.

Robot tracking settings, motor directions and all Pinpoint files are retained.
The motor-aware transfer gate is described in README_MOTOR_AUTONOMOUS.md. See
README_PINPOINT.md for the Expansion/Control Hub setup and pod checks.

## Validation and robot check

All 79 production Java files compile together against the available FTC SDK
12.0.0, Road Runner and Dashboard dependency classes with Java 8 settings.
Offline suites cover the new motor response, prior velocity correction,
Blocks, servo/transfer gating, shake, telemetry and Pinpoint behavior.

In 36 paired first-order motor models at 2250 RPM, startup averaged
1.243 -> 1.015 seconds and READY recovery after a 450-RPM drop averaged
0.555 -> 0.335 seconds. Startup and recovery each improved in 35 of 36 cases.
Models vary response time, command latency and persistent RPM bias. Additional
checks exercise repeated noisy shot cycles at 1000, 2250, 4000 and 5800 RPM,
boost time limits, overspeed release, sample gaps, stopped rotors and faults.
These figures are simulations, not measured timings from your robot.

After installation, use your normal target/tolerance and time START to READY,
then watch raw RPM through a short shooting sequence. Confirm that each ball
recovers into your selected band without sustained overshoot. A full Android
APK build and physical robot tests must be performed in Android Studio/on
your robot; neither was available in this environment.
