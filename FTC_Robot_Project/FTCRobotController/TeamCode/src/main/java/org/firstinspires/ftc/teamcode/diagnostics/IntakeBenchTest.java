package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import java.util.Set;

/**
 * FTC SDK 12, standalone. Commands ONLY the configured motor named "intake".
 * Use Hardware Inventory and trace its wire before testing the assembled intake.
 * Does not map drive motors, a launcher, loader or camera. Color sensor optional.
 *
 * INIT: UP/DOWN selects 15%, 25%, 35% or 45% power. No movement in INIT.
 * START: release A/B, then hold RIGHT BUMPER + A for positive power, or RB + B
 * for negative power. Release either to stop. Switching A/B without releasing,
 * pressing both, or dropping RB locks out power until A/B are both released.
 * Runs WHILE HELD. Y, while stopped with A/B released, takes a local count
 * baseline; it never resets the encoder. STOP and exceptions command intake off.
 *
 * Positive/negative do not yet mean intake/eject: observe which way pulls in.
 * Color readings use starting yellow thresholds and do NOT control the motor.
 * This test does not confirm transfer into the shooter, count balls or fire.
 */
@Disabled // Enable after the intake wiring and assembly are confirmed.
@TeleOp(name = "Robot - Intake Bench Test", group = "Preparation")
public class IntakeBenchTest extends LinearOpMode {
    private static final String INTAKE_NAME = "intake", COLOR_NAME = "colorSensor";
    private static final DcMotor.Direction INTAKE_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double[] POWERS = {0.15, 0.25, 0.35, 0.45};
    private DcMotor intake;
    private final ColorReader color = new ColorReader();

    @Override public void runOpMode() throws InterruptedException {
        try {
            intake = hardwareMap.tryGet(DcMotor.class, INTAKE_NAME);
            if (intake == null) { blocked("No motor named intake in the active configuration"); return; }
            if (hasDriveAlias(hardwareMap.getNamesOf(intake))) {
                // Do not touch a device that is also named as a drive motor.
                intake = null;
                blocked("The intake name aliases a drive motor. Correct the configuration first."); return;
            }
            intake.setPower(0);
            intake.setDirection(INTAKE_DIRECTION);
            intake.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            color.initialize();
            telemetry.setMsTransmissionInterval(100);
            int level = 0;
            boolean oldUp = false, oldDown = false;
            while (opModeInInit()) {
                if (gamepad1.dpad_up && !oldUp) level = Math.min(3, level + 1);
                if (gamepad1.dpad_down && !oldDown) level = Math.max(0, level - 1);
                oldUp = gamepad1.dpad_up; oldDown = gamepad1.dpad_down;
                telemetry.addLine("INTAKE BENCH TEST: INIT commands zero power.");
                telemetry.addData("Configured connection", "%s | port %d", intake.getController().getConnectionInfo(), intake.getPortNumber());
                telemetry.addData("Selected power (UP/DOWN)", "%.0f%%", 100 * POWERS[level]);
                telemetry.addLine("START, release A/B, then hold RB+A positive or RB+B negative.");
                telemetry.addLine("Trace the intake wire first. Observe which sign pulls a ball inward.");
                color.show(color.read()); telemetry.update(); sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;
            HoldGate gate = new HoldGate();
            int sequence = 0, baseline = intake.getCurrentPosition(), previousCommand = 0, lastCommand = 0;
            double runStarted = 0, lastRunSeconds = 0;
            boolean oldY = false;
            StableSignal yellow = new StableSignal();
            while (opModeIsActive()) {
                double now = System.nanoTime() * 1e-9;
                int mask = (gamepad1.a ? 1 : 0) | (gamepad1.b ? 2 : 0);
                int command = gate.update(mask, gamepad1.right_bumper);
                if (gate.sequence != sequence) {
                    baseline = intake.getCurrentPosition(); runStarted = now;
                    lastCommand = command; sequence = gate.sequence;
                }
                double power = commandedPower(command, POWERS[level]);
                intake.setPower(power);
                if (command == 0 && previousCommand != 0) lastRunSeconds = now - runStarted;
                previousCommand = command;
                if (gamepad1.y && !oldY && command == 0 && mask == 0) {
                    baseline = intake.getCurrentPosition(); lastRunSeconds = 0; lastCommand = 0;
                }
                oldY = gamepad1.y;
                ColorReading reading = color.read();
                yellow.update(reading.yellow, now);
                telemetry.addLine("Hold RB+A positive / RB+B negative. Release to stop.");
                telemetry.addData("Status", command != 0 ? "RUNNING WHILE HELD"
                        : mask != 0 ? "STOPPED: release both A/B before restarting" : "STOPPED / READY");
                telemetry.addData("Commanded power / last sign", "%+.2f / %+d", power, lastCommand);
                telemetry.addData("Powered run seconds", "%.2f", command != 0 ? now - runStarted : lastRunSeconds);
                telemetry.addData("Encoder / delta since last press", "%d / %+d", intake.getCurrentPosition(), intake.getCurrentPosition() - baseline);
                telemetry.addLine("Encoder delta stays live after release; a coast may add ticks.");
                color.show(reading);
                telemetry.addData("Starting yellow candidate stable 0.12 s", yellow.onFor(now, 0.12));
                telemetry.addLine("Color is observation only. It does not stop or start this manual test.");
                telemetry.update(); sleep(15);
            }
        } catch (RuntimeException e) {
            stopIntake(); blocked("Intake test stopped: " + e.toString());
        } finally { stopIntake(); color.close(); }
    }

    private void blocked(String reason) throws InterruptedException {
        while (!isStopRequested()) {
            telemetry.addData("NOT RUNNING", reason); telemetry.update(); sleep(100);
        }
    }
    private void stopIntake() {
        if (intake != null) { try { intake.setPower(0); } catch (RuntimeException ignored) { } }
    }
    static boolean hasDriveAlias(Set<String> names) {
        return names.contains("frontLeft") || names.contains("backLeft")
                || names.contains("frontRight") || names.contains("backRight");
    }
    static double commandedPower(int sign, double magnitude) {
        if ((sign != -1 && sign != 1) || !Double.isFinite(magnitude) || magnitude < 0 || magnitude > 0.45) return 0;
        return sign * magnitude;
    }
    static final class HoldGate {
        private boolean armed;
        private int activeMask;
        int sequence;
        int update(int mask, boolean enable) {
            if (mask == 0) { armed = true; activeMask = 0; return 0; }
            if (!enable || (mask != 1 && mask != 2)) { armed = false; activeMask = 0; return 0; }
            if (activeMask != 0 && activeMask != mask) { armed = false; activeMask = 0; }
            else if (activeMask == 0 && armed) { armed = false; activeMask = mask; sequence++; }
            return activeMask == 1 ? 1 : activeMask == 2 ? -1 : 0;
        }
    }
    static final class StableSignal {
        private double since = Double.NaN;
        void update(boolean on, double now) {
            if (!on || !Double.isFinite(now)) since = Double.NaN;
            else if (!Double.isFinite(since) || now < since) since = now;
        }
        boolean onFor(double now, double seconds) {
            return Double.isFinite(since) && Double.isFinite(now) && now - since >= seconds;
        }
    }
    static final class ColorReading {
        final double[] hsv;
        final boolean yellow;
        ColorReading(double r, double g, double b, double minValue) {
            hsv = rgbToHsv(r, g, b);
            yellow = Double.isFinite(hsv[0]) && Double.isFinite(hsv[1]) && Double.isFinite(hsv[2])
                    && hsv[0] >= 35 && hsv[0] <= 75 && hsv[1] >= 0.40 && hsv[2] >= minValue;
        }
        static ColorReading invalid() { return new ColorReading(Double.NaN, Double.NaN, Double.NaN, 1); }
    }
    private final class ColorReader {
        private ColorSensor raw;
        private NormalizedColorSensor normalized;
        private ColorSensor ledSensor;
        private boolean ledOn;
        private String status = "Optional colorSensor not configured";
        void initialize() {
            try {
                raw = hardwareMap.tryGet(ColorSensor.class, COLOR_NAME);
                normalized = hardwareMap.tryGet(NormalizedColorSensor.class, COLOR_NAME);
                status = normalized != null ? "Normalized RGB" : raw != null ? "Raw RGB" : status;
                if (raw != null) {
                    ledSensor = raw;
                    try { ledSensor.enableLed(true); ledOn = true; }
                    catch (RuntimeException ignored) { status += " (LED control unavailable)"; }
                }
            } catch (RuntimeException e) { disable("Color setup error: " + e.toString()); }
        }
        ColorReading read() {
            try {
                if (normalized != null) {
                    NormalizedRGBA c = normalized.getNormalizedColors();
                    return new ColorReading(c.red, c.green, c.blue, 0.008);
                }
                if (raw != null) return new ColorReading(raw.red(), raw.green(), raw.blue(), 20);
            } catch (RuntimeException e) { disable("Color read error: " + e.toString()); }
            return ColorReading.invalid();
        }
        private void disable(String why) { status = why; raw = null; normalized = null; }
        void show(ColorReading r) {
            telemetry.addData("Optional color sensor", status);
            telemetry.addData("Hue / saturation / value", "%.1f / %.3f / %.5f", r.hsv[0], r.hsv[1], r.hsv[2]);
            telemetry.addData("Starting yellow candidate", r.yellow);
        }
        void close() {
            if (ledOn && ledSensor != null) { try { ledSensor.enableLed(false); } catch (RuntimeException ignored) { } }
        }
    }
    static double[] rgbToHsv(double r, double g, double b) {
        if (!Double.isFinite(r) || !Double.isFinite(g) || !Double.isFinite(b) || r < 0 || g < 0 || b < 0)
            return new double[] {Double.NaN, Double.NaN, Double.NaN};
        double high = Math.max(r, Math.max(g, b)), low = Math.min(r, Math.min(g, b)), delta = high - low, hue = 0;
        if (delta > 0) {
            if (high == r) hue = 60 * (((g - b) / delta) % 6);
            else if (high == g) hue = 60 * ((b - r) / delta + 2);
            else hue = 60 * ((r - g) / delta + 4);
            if (hue < 0) hue += 360;
        }
        return new double[] {hue, high == 0 ? 0 : delta / high, high};
    }
}
