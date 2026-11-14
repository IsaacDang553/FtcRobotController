package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import java.util.Locale;

/**
 * FTC SDK 12. Maps only colorSensor, never any motors, servos or camera.
 * Normalized RGB is preferred; raw RGB is the fallback. Never mixes their scales.
 * A: hold with yellow ball at intake. B: hold with empty intake. X: hold with a
 * blue/non-yellow object. Y: clear all samples (release A/B/X first).
 * Record telemetry for all three groups; thresholds shown are starting values.
 * Sampling only works after START. No thresholds are changed or saved by this file.
 */
@Disabled // Enable when ready to calibrate the mounted color sensor.
@TeleOp(name = "Robot - Ball Color Calibration", group = "Preparation")
public class BallColorCalibration extends LinearOpMode {
    private static final String NAME = "colorSensor";
    private static final double HUE_MIN = 35, HUE_MAX = 75, SAT_MIN = 0.40;
    private static final double NORMALIZED_VALUE_MIN = 0.008, RAW_VALUE_MIN = 20;
    private final Samples[] samples = {new Samples(), new Samples(), new Samples()};

    @Override public void runOpMode() throws InterruptedException {
        ColorSensor raw = hardwareMap.tryGet(ColorSensor.class, NAME);
        NormalizedColorSensor normalized = hardwareMap.tryGet(NormalizedColorSensor.class, NAME);
        DistanceSensor distance = hardwareMap.tryGet(DistanceSensor.class, NAME);
        if (raw == null && normalized == null) {
            while (!isStopRequested()) {
                telemetry.addLine("No configured colorSensor found. Check device name/type/I2C port.");
                telemetry.update(); sleep(100);
            }
            return;
        }
        boolean ledOn = false;
        try {
            if (raw != null) {
                try { raw.enableLed(true); ledOn = true; } catch (UnsupportedOperationException ignored) { }
            }
            telemetry.setMsTransmissionInterval(100);
            boolean oldY = false;
            StableSignal stable = new StableSignal();
            while (!isStopRequested()) {
                double r, g, b, alpha;
                if (normalized != null) {
                    NormalizedRGBA n = normalized.getNormalizedColors();
                    r = n.red; g = n.green; b = n.blue; alpha = n.alpha;
                } else {
                    r = raw.red(); g = raw.green(); b = raw.blue(); alpha = raw.alpha();
                }
                double[] hsv = hsv(r, g, b);
                double minValue = normalized != null ? NORMALIZED_VALUE_MIN : RAW_VALUE_MIN;
                boolean candidate = isYellow(hsv, minValue);
                double now = System.nanoTime() * 1e-9;
                stable.update(candidate, now);
                int mask = (gamepad1.a ? 1 : 0) | (gamepad1.b ? 2 : 0) | (gamepad1.x ? 4 : 0);
                if (isStarted()) {
                    if (gamepad1.y && !oldY && mask == 0)
                        for (Samples s : samples) s.clear();
                    if (mask != 0 && (mask & (mask - 1)) == 0 && !gamepad1.y)
                        samples[Integer.numberOfTrailingZeros(mask)].add(hsv);
                }
                oldY = gamepad1.y;
                telemetry.addLine("COLOR CALIBRATION: no actuators are mapped.");
                telemetry.addData("Scale", normalized != null ? "NORMALIZED (nominal 0..1)" : "RAW sensor units");
                telemetry.addData("RGB / alpha", "%.5f %.5f %.5f / %.5f", r, g, b, alpha);
                telemetry.addData("H / S / V", "%.1f deg / %.3f / %.5f", hsv[0], hsv[1], hsv[2]);
                telemetry.addData("Starting threshold candidate", candidate);
                telemetry.addData("Candidate stable 0.12 s", stable.onFor(now, 0.12));
                if (distance != null) {
                    double cm = distance.getDistance(DistanceUnit.CM);
                    telemetry.addData("Distance cm (display only)", Double.isFinite(cm) && cm > 0 ? cm : "invalid / out of range");
                }
                telemetry.addLine(isStarted() ? "HOLD A=YELLOW  B=EMPTY  X=OTHER. Y=clear (others released)."
                        : "START enables sampling; keep normal intake lighting and sensor position.");
                telemetry.addData("Yellow", samples[0].summary());
                telemetry.addData("Empty", samples[1].summary());
                telemetry.addData("Other", samples[2].summary());
                telemetry.addLine("All-zero RGB means no usable color signal; it is not a calibrated empty intake.");
                telemetry.update(); sleep(20);
            }
        } catch (RuntimeException e) {
            while (!isStopRequested()) {
                telemetry.addData("Color calibration stopped", e.toString());
                telemetry.addLine("Check colorSensor name, sensor type, I2C wiring and selected hub/port.");
                telemetry.update(); sleep(100);
            }
        } finally {
            if (ledOn && raw != null) {
                try { raw.enableLed(false); } catch (RuntimeException ignored) { }
            }
        }
    }

    static double[] hsv(double r, double g, double b) {
        if (!Double.isFinite(r) || !Double.isFinite(g) || !Double.isFinite(b) || r < 0 || g < 0 || b < 0)
            return new double[] {Double.NaN, Double.NaN, Double.NaN};
        double max = Math.max(r, Math.max(g, b)), min = Math.min(r, Math.min(g, b));
        double d = max - min, h = 0;
        if (d > 0) {
            if (max == r) h = 60 * (((g - b) / d) % 6);
            else if (max == g) h = 60 * ((b - r) / d + 2);
            else h = 60 * ((r - g) / d + 4);
            if (h < 0) h += 360;
        }
        return new double[] {h, max == 0 ? 0 : d / max, max};
    }
    static boolean isYellow(double[] v, double minimum) {
        return Double.isFinite(v[0]) && Double.isFinite(v[1]) && Double.isFinite(v[2])
                && v[0] >= HUE_MIN && v[0] <= HUE_MAX && v[1] >= SAT_MIN && v[2] >= minimum;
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
    static final class Samples {
        int count;
        final double[] low = new double[3], high = new double[3], mean = new double[3];
        void clear() { count = 0; }
        void add(double[] v) {
            for (double value : v) if (!Double.isFinite(value)) return;
            count++;
            for (int i = 0; i < 3; i++) {
                if (count == 1) { low[i] = high[i] = mean[i] = v[i]; }
                else {
                    low[i] = Math.min(low[i], v[i]); high[i] = Math.max(high[i], v[i]);
                    mean[i] += (v[i] - mean[i]) / count;
                }
            }
        }
        String summary() {
            if (count == 0) return "no samples";
            return String.format(Locale.US,
                    "n=%d | H %.1f..%.1f S %.3f..%.3f V %.5f..%.5f | mean %.1f/%.3f/%.5f",
                    count, low[0], high[0], low[1], high[1], low[2], high[2], mean[0], mean[1], mean[2]);
        }
    }
}
