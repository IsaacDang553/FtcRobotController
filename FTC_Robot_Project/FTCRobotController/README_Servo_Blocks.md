# Reusable servo Blocks with live RPM monitoring

Updated December 4, 2026.

## Install

The update ZIP includes eight matching Java files, with their full TeamCode
paths, and this guide. Copy/replace them together in your existing project.
There are no Gradle changes and no new Driver Station OpModes. Build and
install the Robot Controller app, then refresh the Blocks editor. The new
short category is Java Classes > Servos. RPM and Transfer remain available.

Use the exact hardware configuration name in each block. Names such as
"transfer", "intake", and "gate" below are examples. Configure each device
as Continuous Rotation Servo or a standard Servo to match its actual mode.
For a CR servo, power is -1 to +1, not 0 to 100: 0.5 means half forward,
-0.5 means half reverse, and 0 means stopped. Position values are 0 to 1.

## Blocks

| Block | What it does | Where to use it |
|---|---|---|
| Servos.power(name, power) | Run a CR servo continuously until changed or stopped. Independent of RPM. | Intake control or manual transfer. |
| Servos.powerReady(name, power) | Arm a CR servo to run only while the held flywheel RPM is steadily ready. Returns immediately; a monitor continues checking. | TeleOp loops or continuous autonomous feed. |
| Servos.pulse(name, power, poweredMs, timeoutMs, requireRpm) | Run a bounded CR pulse and stop. With requireRpm=true, wait for readiness, pause on a dip, and require settled recovery afterward. | A statement inside REPEAT, IF, or WHILE. This block waits until finished or cancelled. |
| Servos.position(name, position) | Command a standard servo position and return immediately. | Ordinary positional mechanisms. |
| Servos.positionReady(name, active, rest) | Command the active position only while RPM is steadily ready; otherwise command rest. Returns immediately. | A standard servo gate with measured active/rest positions. |
| Servos.ready() | A fresh Boolean readiness check using the stricter servo monitoring conditions below. | IF conditions, WHILE conditions, or telemetry. |
| Servos.ok(name) | Boolean: the named channel's last pulse completed successfully. | IF after a pulse. It does not detect a ball or a made shot. |
| Servos.status(name) | Text describing the named command's current state or error. | Telemetry addData. |
| Servos.stop(name) | Stop a CR channel, cancel its pulse, or return an RPM-gated positional channel to rest. | Button release or end of an action. |
| Servos.stopAll() | Stop all channels commanded through this framework. | End of the routine or operator cancel. |

All outputs also stop on OpMode stop or next-OpMode initialization. A standard
servo given an ordinary position command retains that target: this framework
cannot measure and freeze its current physical angle. Only positionReady
has an explicit rest position to return to. Stopping servos does not stop
the flywheel; set its RPM to 0 separately.

## What "steadily ready" means

Start the wheel with RPM.holdFlywheelRpm(target, tolerance) first. The servo
monitor runs with a nominal 20 ms delay between updates and requests a fresh
encoder reading even while other Blocks execute. It requires all of these:

- A valid active flywheel hold belonging to the same OpMode, without a fault.
- Actual encoder RPM inside the current target plus/minus the effective
  tolerance, using raw readings rather than smoothing away dips or overspeed.
- The configured RPM_SETTLE_SECONDS continuously in range, currently 0.22 s,
  with at least five distinct samples and the flywheel controller reporting ready.
- A sample no more than 100 ms old and no gap greater than 100 ms between
  samples. A missed interval restarts the steady check.

Target, tolerance, or controller changes restart settling. Tolerance uses the
flywheel's live effective band, including its existing 10%-of-target limit at
low RPM. No tolerance is silently widened to force readiness. For example,
2250 RPM with tolerance 30 requires measured RPM between 2220 and 2280.

Any sampled out-of-band reading pauses a gated CR servo or commands a gated
position servo to rest. Feeding resumes only after a new steady interval.
RPM hold off or fault cancels/disarms the request; restarting RPM alone does
not restart that servo. Give a new command to rearm it. Existing controller
fault checks, including configured sustained-current protection, still apply.
No extra sensors are required or assumed present.

This is sampled control. Android scheduling, Hub communication and mechanism
inertia add delay, so 20 ms is a nominal polling interval, not an instantaneous
physical stop guarantee. A ball already entering the wheel cannot be recalled.

## TeleOp with gamepad buttons

Create these blocks inside the active TeleOp loop after waitForStart:

    RPM.updateFlywheelToggle(2250, gamepad1.right_bumper, gamepad1.b)

    IF gamepad1.a
        Servos.powerReady("transfer", 0.5)
    ELSE
        Servos.stop("transfer")

    IF gamepad1.x
        Servos.power("intake", 0.6)
    ELSE
        Servos.stop("intake")

    telemetry.addData("Transfer", Servos.status("transfer"))
    RPM.showRpm()

The RPM toggle must see its usual released-to-pressed edge. Hold A to request
feed; release A to stop it. The transfer keeps checking readiness between
iterations. The intake can run while the wheel is off. Identical repeated
powerReady calls do not restart the servo or its steady timer.

If you want to make the IF condition yourself, Servos.ready() fits its Boolean
socket. Use powerReady inside that branch to retain background monitoring:

    IF gamepad1.a AND Servos.ready()
        Servos.powerReady("transfer", 0.5)
    ELSE
        Servos.stop("transfer")

A one-time IF ready followed by ordinary power would only check once. Use
powerReady or positionReady when you want continuing RPM protection.

## Autonomous bounded pulses

    waitForStart
    RPM.holdFlywheelRpm(2250, 30)
    set allOk to true

    REPEAT [number of calibrated feed pulses] TIMES
        IF allOk
            Servos.pulse("transfer", 0.5, 300, 5000, true)
            set allOk to Servos.ok("transfer")

    Servos.stopAll()
    RPM.holdFlywheelRpm(0, 30)
    telemetry.addData("Transfer", Servos.status("transfer"))
    RPM.showRpm()

Both times are milliseconds. Powered time counts only while CR power is on;
RPM pauses do not consume it. Total timeout includes waiting, powered time,
and recovery, and must be greater than powered time. At the end of a gated
pulse, power becomes 0 and a fresh steady interval is required before success.
With requireRpm=false the pulse works without a flywheel hold.

300 ms and 0.5 power are uncalibrated examples. Find the direction, power,
and pulse duration on your mechanism. A CR servo has no built-in position or
ball-count feedback, so one pulse does not inherently mean one ball. A
standard position servo also supplies no measured completion feedback here.

Devices keep independent commands. Names resolving to the same controller
port share one channel; a new command replaces the older one. Existing
Transfer.feed/stop/ok/status blocks use this same owner. Avoid driving an
owned servo with separate native servo power blocks. The legacy
RPM.tryFeedOneBall block remains for a configured positional pusher. A port
already reserved by that legacy feeder is rejected by Servos; use the explicit
RPM.holdFlywheelRpm two-input block with the generic framework instead.

## Verification

All 76 TeamCode Java files compiled together with Java 8 settings against
the available FTC SDK 12 dependencies. SDK block discovery found all ten
Servos exports. 282 assertions passed across the generic framework,
Transfer compatibility, RPM telemetry, and RPM stability checks, including
background gating while the caller sleeps, live target/tolerance changes,
fresh settling after dips and pulses, stale samples, cancellation, aliases,
separate intake control, and OpMode cleanup.

A complete Android Gradle APK build was not run here because the Android SDK
is not installed in this workspace. Build/deploy in Android Studio and verify
servo direction and timing physically before feeding balls.
