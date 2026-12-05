# RPM hold correction for persistent underspeed

Updated December 4, 2026.

You reported a 2250 RPM request sitting around 2000-2200 RPM before feeding.
The previous Blocks controller sent the selected velocity to the Hub and
waited for the raw encoder reading to satisfy readiness. A persistent offset
could therefore prevent the transfer from running for most of the auto.

## Install and keep the same Blocks

Use the complete FTC_TeamCode_Replacement.zip so the matching controller,
Blocks bridge, settings and new helper are installed together. Build/install
the Robot Controller app and refresh Blocks. Your existing call remains:

    RPM.holdFlywheelRpm(2250, 50)

Your timer layout, intake power, transfer calls and parking/shake timing keep
their existing inputs. There are no new Blocks to insert. This correction is
enabled for the RPM Blocks session through
AdvancedSettings.BLOCKS_FLYWHEEL_AUTO_TRIM, default true. The standalone Java
flywheel tester retains its existing control mode; this release targets the
Blocks RPM hold used by your autonomous program.

All four changed Java files belong together:

- advanced/AdvancedSettings.java
- advanced/FlywheelVelocityTrim.java
- advanced/FlywheelShooter.java
- advanced/FlywheelBlocks.java

The existing sampleTime(), settleSeconds(), ownsFeeder(), setToleranceRpm()
and telemetry overloads are retained in the matching FlywheelShooter file.

## What changed

The Hub still runs its encoder velocity loop. A slower outer correction now
adjusts the internal velocity request when measured speed has a persistent
offset. The logical shot target stays 2250 RPM. For example, it can gradually
request somewhat more velocity internally to bring a measured 2125 RPM back
toward the desired 2250 RPM. It can also correct a sustained overspeed bias.

The correction is bounded to 12% of the shot target, with a maximum change
rate of 125 RPM per second (lower at low targets). It cannot command above
the configured MAX_WHEEL_RPM. At 2250 RPM its correction range is at most
plus/minus 270 RPM. These are limits on the internal command correction,
not an assertion that the physical motor can reach every requested speed.

Learning updates no faster than once per 50 ms, even when telemetry and
servo checks call the shooter more frequently. It waits through initial
spin-up and a steady trend before adjusting. A rapid measured speed change
pauses learning for at least 0.25 seconds so a brief ball-load dip is not
treated as a steady motor bias. Long or stale sampling intervals do not
integrate additional correction. A target change, stop or fault clears it.

Only the learning trend is filtered. Actual RPM telemetry and readiness use
the unfiltered encoder reading. With your 50 RPM tolerance, feeding still
requires measured speed inside 2200-2300 RPM, fresh samples, the configured
0.22-second settling interval and a fault-free hold. No wider readiness
range or timed forced-feed fallback has been added.

The current protection settings and RPM fault behavior remain in place.
If the wheel cannot physically reach the band because of an obstruction,
insufficient voltage or incorrect encoder scale, this correction cannot
guarantee a shot. It will not deliberately feed outside the selected band.

## First robot check

Keep your 2250 target and 50 tolerance. Watch the existing three telemetry
rows while the wheel spins up, with the intake at your current 0.17 setting.
Actual RPM should move toward the target rather than remaining well below
it. The transfer should begin after measured speed settles in range.

Then check a ball passing through: the transfer should pause on an out-of-band
dip and resume after measured recovery. Stop still disarms feeding. If the
wheel remains far below target, capture the actual RPM and any Flywheel fault
row so the next adjustment can use physical data. Turning the correction off
for comparison is possible by setting BLOCKS_FLYWHEEL_AUTO_TRIM=false before
initializing the next OpMode.

## Validation and scope

All 79 TeamCode Java files compile together against the available FTC SDK 12
dependencies. Tests use modeled steady offsets of 50, 125 and 250 RPM below
target, plus sustained overspeed, noisy encoder readings, brief raw overspeed,
shot-like load dips, changed load, bounds, stop/fault and reset behavior. A
real exported Blocks/session path with biased fake motor hardware reaches
measured readiness and enables the CR transfer. Existing RPM telemetry,
stability, generic servo, Transfer and timed-shake checks also pass.

These are offline control tests, not a calibration of your physical flywheel.
A full Android Gradle APK build and physical shot/parking test still require
your Android Studio installation and robot.

For the underlying Hub motor-control API, FIRST documents per-port velocity
PIDF configuration and motor-specific tuning here:
https://ftc-docs.firstinspires.org/en/latest/programming_resources/shared/pidf_coefficients/pidf-coefficients.html
The bounded outer correction described above is this project's implementation;
the example PIDF values in that document are not copied as motor tuning.
