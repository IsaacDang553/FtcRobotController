# Transfer Blocks compatibility

Updated December 4, 2026.

Transfer.feed(name, power, poweredMs, timeoutMs), Transfer.stop(),
Transfer.ok(), and Transfer.status() remain available with the same inputs.
They now share device ownership and the stricter live RPM checks with Servos.

For the general replacement, use Servos.pulse(name, power, poweredMs,
timeoutMs, true), then Servos.ok(name). Both feed methods wait until a
pulse and fresh settled recovery complete or the timeout/cancel occurs.
Servos.powerReady(name, power) returns immediately for continuous RPM-gated
feeding during TeleOp or other Blocks work.

Install all eight matching Java files in Servo_Blocks_Update.zip together.
Read README_Servo_Blocks.md for installation, all blocks, units, and examples.
No new Driver Station OpModes are added. Pulse completion does not detect
a ball or a successful shot; calibrate the actual servo power and duration.
