package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * FTC SDK 12; standalone diagnostic, no Road Runner or helper file needed.
 * FRONT = open forks. First verify individual wheels with the chassis supported.
 *
 * INIT: D-pad left/right selects test; up/down selects power (15/25/35/50%).
 * START does not move anything. Release X/Y/A/B, then hold RIGHT BUMPER and
 * exactly one command button. Releasing either stops immediately.
 * Wheel test: X=frontLeft, Y=frontRight, A=backLeft, B=backRight, positive power.
 * Other tests: A=forward/left/left turn; B=backward/right/right turn.
 * Movement bursts stop after 2 seconds even if held; release before repeating.
 * Individual wheels run while held, capped at 15%.
 * BACK, while stopped with X/Y/A/B released, zeros the IMU heading and deltas.
 *
 * No heading correction, no automatic turn probe, no encoder resets, and no
 * changes to MecanumDrive.java. A label describes the expected motion only:
 * physical wheel location, forward rotation and roller layout must be verified.
 */
@Disabled
@TeleOp(name = "Robot - Drive Commissioning", group = "Preparation")
public class DriveCommissioningTest extends LinearOpMode {
    static final String[] NAMES = {"frontLeft", "backLeft", "frontRight", "backRight"};
    // Array order: physical FL, BL, FR, BR. Hardware names are legacy Hub labels.
    private static final String[] HARDWARE_NAMES = {"frontRight", "backRight", "backLeft", "frontLeft"};
    private static final String[] PORTS = {"Expansion 3", "Expansion 2", "Control 1", "Control 0"};
    private static final DcMotorSimple.Direction[] DIRECTIONS = {
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE
    };
    private static final double[] POWERS = {0.15, 0.25, 0.35, 0.50};
    private static final String[] TESTS = {"INDIVIDUAL WHEELS", "FORWARD / BACKWARD",
            "STRAFE LEFT / RIGHT", "TURN LEFT / RIGHT"};
    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final int[] baseline = new int[4];
    private IMU imu;
    private String imuStatus = "not available";
    private double zeroYaw;

    @Override public void runOpMode() throws InterruptedException {
        try {
            for (LynxModule hub : hardwareMap.getAll(LynxModule.class))
                hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            StringBuilder missing = new StringBuilder();
            for (int i = 0; i < 4; i++) {
                motors[i] = hardwareMap.tryGet(DcMotorEx.class, HARDWARE_NAMES[i]);
                if (motors[i] == null) { missing.append(NAMES[i]).append(" (config ").append(HARDWARE_NAMES[i]).append(") "); continue; }
                motors[i].setPower(0);
                motors[i].setDirection(DIRECTIONS[i]);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            if (missing.length() > 0) {
                reportBlocked("Missing configured motor: " + missing);
                return;
            }
            try {
                imu = hardwareMap.tryGet(IMU.class, "imu");
                if (imu != null) {
                    boolean ok = imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                            RevHubOrientationOnRobot.UsbFacingDirection.DOWN)));
                    if (!ok) throw new IllegalStateException("IMU initialization returned false");
                    imuStatus = "Logo RIGHT / USB DOWN; check physical rotation sign";
                }
            } catch (RuntimeException e) { imu = null; imuStatus = e.toString(); }

            int mode = 0, level = 0;
            boolean oldLeft = false, oldRight = false, oldUp = false, oldDown = false;
            telemetry.setMsTransmissionInterval(100);
            takeBaseline();
            zeroYaw = yaw();
            while (opModeInInit()) {
                if (gamepad1.dpad_left && !oldLeft) mode = (mode + 3) % 4;
                if (gamepad1.dpad_right && !oldRight) mode = (mode + 1) % 4;
                if (gamepad1.dpad_up && !oldUp) level = Math.min(3, level + 1);
                if (gamepad1.dpad_down && !oldDown) level = Math.max(0, level - 1);
                oldLeft = gamepad1.dpad_left; oldRight = gamepad1.dpad_right;
                oldUp = gamepad1.dpad_up; oldDown = gamepad1.dpad_down;
                telemetry.addLine("INIT: no movement. Front = open forks.");
                telemetry.addLine("D-pad LEFT/RIGHT: test. UP/DOWN: power.");
                telemetry.addData("Selected test", TESTS[mode]);
                telemetry.addLine(controls(mode));
                telemetry.addData("Power", "%.0f%%", 100 * (mode == 0 ? 0.15 : POWERS[level]));
                telemetry.addLine("First: support chassis with all drive wheels clear of floor.");
                telemetry.addLine("START, release X/Y/A/B, then hold RIGHT BUMPER + one button.");
                showReadings(new double[4]);
                telemetry.update();
                sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;
            takeBaseline(); zeroYaw = yaw();
            HoldGate gate = new HoldGate();
            int lastSequence = 0;
            double started = 0, lastRunSeconds = 0;
            int lastButton = -1;
            boolean oldBack = false, wasRunning = false;
            double[] requested = new double[4];
            while (opModeIsActive()) {
                // Fixed order is X, Y, A, B, independent of drivetrain array order.
                int mask = (gamepad1.x ? 1 : 0) | (gamepad1.y ? 2 : 0)
                        | (gamepad1.a ? 4 : 0) | (gamepad1.b ? 8 : 0);
                int allowed = mode == 0 ? 15 : 12;
                int button = gate.update(mask, gamepad1.right_bumper, allowed);
                double now = System.nanoTime() * 1e-9;
                if (gate.sequence != lastSequence) {
                    takeBaseline(); zeroYaw = yaw(); started = now;
                    lastSequence = gate.sequence;
                    lastButton = button;
                    lastRunSeconds = 0;
                }
                if (wasRunning || button >= 0) lastRunSeconds = Math.max(0, now - started);
                boolean timedOut = button >= 0 && mode != 0 && now - started >= 2.0;
                if (timedOut) { gate.lock(); button = -1; }
                requested = powers(mode, button, mode == 0 ? 0.15 : POWERS[level]);
                for (int i = 0; i < 4; i++) motors[i].setPower(requested[i]);
                wasRunning = button >= 0;

                if (gamepad1.back && !oldBack && mask == 0 && button < 0) {
                    if (imu != null) imu.resetYaw();
                    zeroYaw = yaw(); takeBaseline();
                    lastButton = -1; lastRunSeconds = 0;
                }
                oldBack = gamepad1.back;
                telemetry.addData("Test", TESTS[mode]);
                telemetry.addLine(controls(mode));
                telemetry.addData("Last command", commandLabel(mode, lastButton));
                telemetry.addData("Last powered time s", "%.2f", lastRunSeconds);
                telemetry.addData("Selected power", "%.0f%%", 100 * (mode == 0 ? 0.15 : POWERS[level]));
                if (mode == 3) telemetry.addLine("Timed turn test; no 90-degree target.");
                telemetry.addData("Status", button >= 0 ? "RUNNING WHILE HELD"
                        : timedOut ? "2-second limit: release X/Y/A/B to repeat"
                        : mask != 0 ? "STOPPED: release X/Y/A/B; hold RB before command"
                        : "STOPPED / READY");
                telemetry.addLine("Pure wheel pattern; IMU is monitoring only.");
                showReadings(requested);
                telemetry.update();
                sleep(15);
            }
        } finally { stopAll(); }
    }

    private void reportBlocked(String reason) throws InterruptedException {
        while (!isStopRequested()) {
            telemetry.addData("BLOCKED: no test power", reason);
            telemetry.update(); sleep(100);
        }
    }
    private void takeBaseline() {
        for (int i = 0; i < 4; i++) baseline[i] = motors[i].getCurrentPosition();
    }
    private double yaw() {
        return imu == null ? Double.NaN : imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
    private void showReadings(double[] p) {
        telemetry.addLine("CORRECTED WHEEL MAP: labels are physical positions.");
        for (int i = 0; i < 4; i++) telemetry.addData(NAMES[i], "%s | config %s | cmd %+.2f | delta %+d",
                PORTS[i], HARDWARE_NAMES[i], p[i], motors[i].getCurrentPosition() - baseline[i]);
        telemetry.addData("IMU", imuStatus);
        telemetry.addData("Yaw change deg", "%.1f", wrap(yaw() - zeroYaw));
        telemetry.addLine("Physical LEFT turn should increase yaw with correct IMU orientation.");
    }
    private void stopAll() {
        for (DcMotorEx m : motors) if (m != null) {
            try { m.setPower(0); } catch (RuntimeException ignored) { }
        }
    }
    static String controls(int mode) {
        switch (mode) {
            case 0: return "RB + X=frontLeft / Y=frontRight / A=backLeft / B=backRight";
            case 1: return "RB + A=FORWARD; RB + B=BACKWARD";
            case 2: return "RB + A=STRAFE LEFT; RB + B=STRAFE RIGHT";
            case 3: return "RB + A=TURN LEFT; RB + B=TURN RIGHT (timed)";
            default: return "Invalid test";
        }
    }
    static String commandLabel(int mode, int button) {
        if (button < 0) return "none";
        if (mode == 0 && button < 4) return NAMES[new int[] {0, 2, 1, 3}[button]];
        if (button != 2 && button != 3) return "none";
        boolean a = button == 2;
        if (mode == 1) return a ? "FORWARD" : "BACKWARD";
        if (mode == 2) return a ? "STRAFE LEFT" : "STRAFE RIGHT";
        if (mode == 3) return a ? "TURN LEFT (timed)" : "TURN RIGHT (timed)";
        return "none";
    }
    static double wrap(double a) {
        if (!Double.isFinite(a)) return Double.NaN;
        return Math.toDegrees(Math.atan2(Math.sin(Math.toRadians(a)), Math.cos(Math.toRadians(a))));
    }
    /** All arrays are ordered FL, BL, FR, BR; signs relative to configured forward. */
    static double[] powers(int mode, int button, double p) {
        double[] result = new double[4];
        if (button < 0 || !Double.isFinite(p) || p < 0 || p > 0.50) return result;
        if (mode == 0) {
            if (button > 3) return result;
            int[] wheel = {0, 2, 1, 3};
            result[wheel[button]] = Math.min(p, 0.15);
        } else {
            if (button != 2 && button != 3) return result;
            double s = button == 2 ? p : -p;
            if (mode == 1) return new double[] {s, s, s, s};
            if (mode == 2) return new double[] {-s, s, s, -s};
            if (mode == 3) return new double[] {-s, -s, s, s};
        }
        return result;
    }

    static final class HoldGate {
        private boolean armed;
        private int active = -1;
        int sequence;
        int update(int mask, boolean held, int allowed) {
            if (mask == 0) { armed = true; active = -1; return -1; }
            if (!held || (mask & ~allowed) != 0 || (mask & (mask - 1)) != 0) {
                lock(); return -1;
            }
            int wanted = Integer.numberOfTrailingZeros(mask);
            if (active >= 0) {
                if (wanted != active) lock();
            } else if (armed) {
                armed = false; active = wanted; sequence++;
            }
            return active;
        }
        void lock() { armed = false; active = -1; }
    }
}
