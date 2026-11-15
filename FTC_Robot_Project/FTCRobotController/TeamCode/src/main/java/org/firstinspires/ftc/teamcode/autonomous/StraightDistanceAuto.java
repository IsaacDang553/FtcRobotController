package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/**
 * A single forward OR backward distance test, using the drive encoders and IMU.
 * FTC SDK only: no Road Runner helper, camera, mechanism or pod is needed.
 *
 * INIT: D-pad RIGHT = forward, LEFT = backward; UP/DOWN = distance in 6-inch
 * steps, limited to 6..36 inches. Default = 12 inches forward. START runs once.
 * Mark a fixed chassis reference point before START. No initial turn probes.
 *
 * Uses the corrected PHYSICAL wheel map, retaining the existing configuration
 * names. First verify the map with Drive Commissioning and verify that a manual
 * left turn increases IMU yaw. Front is the open fork end. Do not rename devices.
 *
 * The scale below comes from ONE paired measurement: 11 in / 436.75 ticks.
 * It is provisional. Encoders estimate wheel travel; wheel slip and sideways
 * motion are not measured. Heading hold corrects rotation, not position drift.
 * This test does not change MecanumDrive's Road Runner parameters.
 *
 * Measure actual floor travel in both directions. See docs/STRAIGHT_DISTANCE_TEST.md.
 */
@Disabled // Keep available for drive-encoder calibration.
@Autonomous(name = "Robot - Distance IMU Test", group = "Team")
public class StraightDistanceAuto extends LinearOpMode {
    static final double INCHES_PER_TICK = 11.0 / 436.75;
    static final String[] ROLES = {"frontLeft", "backLeft", "frontRight", "backRight"};
    static final String[] HARDWARE_NAMES = {"frontRight", "backRight", "backLeft", "frontLeft"};
    static final String[] PORTS = {"Expansion 3", "Expansion 2", "Control 1", "Control 0"};
    static final DcMotorSimple.Direction[] DIRECTIONS = {
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.FORWARD,
            DcMotorSimple.Direction.FORWARD, DcMotorSimple.Direction.REVERSE
    };
    private final DcMotorEx[] motors = new DcMotorEx[4];

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            for (int i = 0; i < motors.length; i++) {
                motors[i] = hardwareMap.get(DcMotorEx.class, HARDWARE_NAMES[i]);
                motors[i].setPower(0);
                motors[i].setDirection(DIRECTIONS[i]);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            for (LynxModule hub : hubs) hub.setBulkCachingMode(LynxModule.BulkCachingMode.AUTO);
            IMU imu = hardwareMap.get(IMU.class, "imu");
            if (!imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                    RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                    RevHubOrientationOnRobot.UsbFacingDirection.DOWN)))) {
                throw new IllegalStateException("IMU initialization failed. Check the active configuration.");
            }
            telemetry.setMsTransmissionInterval(100);

            double distance = 12.0;
            int direction = 1;
            boolean previousUp = false, previousDown = false;
            while (opModeInInit()) {
                if (gamepad1.dpad_right && !gamepad1.dpad_left) direction = 1;
                if (gamepad1.dpad_left && !gamepad1.dpad_right) direction = -1;
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                if (up && !previousUp && !down) distance = Math.min(36.0, distance + 6.0);
                if (down && !previousDown && !up) distance = Math.max(6.0, distance - 6.0);
                previousUp = up;
                previousDown = down;
                telemetry.addLine("DISTANCE TEST - CORRECTED PHYSICAL WHEEL MAP");
                telemetry.addData("Requested move", "%s %.0f in",
                        direction > 0 ? "FORWARD" : "BACKWARD", distance);
                telemetry.addData("Provisional target ticks", "%+.1f", direction * distance / INCHES_PER_TICK);
                telemetry.addLine("INIT: LEFT/RIGHT selects direction; UP/DOWN selects distance.");
                telemetry.addLine("Front = open forks. Verify wheel map and LEFT turn = positive yaw.");
                telemetry.addLine("Mark a fixed chassis point. Keep level and still, then START.");
                telemetry.addLine("START drives once. STOP stops motion. No turn probes or A press.");
                telemetry.addData("IMU mounting", "Logo RIGHT / USB DOWN");
                telemetry.addData("Yaw", "%+.1f deg", readYaw(imu));
                telemetry.update();
                sleep(30);
            }
            waitForStart();
            if (isStopRequested()) return;

            int[] start = readPositions(hubs);
            Controller controller = new Controller(direction * distance, readYaw(imu));
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && !controller.finished()) {
                int[] delta = deltas(readPositions(hubs), start);
                double yaw = readYaw(imu);
                controller.update(timer.seconds(), delta, yaw);
                if (!opModeIsActive()) break;
                for (int i = 0; i < motors.length; i++) motors[i].setPower(controller.powers[i]);
                show(controller);
                sleep(20);
            }
            stopMotors();
            if (!opModeIsActive()) return;

            // Include braking/coasting in the final frozen encoder measurement.
            ElapsedTime braking = new ElapsedTime();
            while (opModeIsActive() && braking.seconds() < 1.0) {
                controller.captureStoppedReading(deltas(readPositions(hubs), start), readYaw(imu));
                show(controller);
                sleep(20);
            }
            if (!opModeIsActive()) return;
            controller.captureStoppedReading(deltas(readPositions(hubs), start), readYaw(imu));
            while (opModeIsActive()) {
                show(controller);
                sleep(100);
            }
        } finally {
            stopMotors();
        }
    }

    private int[] readPositions(List<LynxModule> hubs) {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        int[] result = new int[4];
        for (int i = 0; i < result.length; i++) result[i] = motors[i].getCurrentPosition();
        return result;
    }

    static int[] deltas(int[] now, int[] start) {
        int[] result = new int[4];
        // Int subtraction also handles one signed encoder-counter wrap.
        for (int i = 0; i < result.length; i++) result[i] = now[i] - start[i];
        return result;
    }

    private static double readYaw(IMU imu) {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }

    private void stopMotors() {
        for (DcMotorEx motor : motors) {
            if (motor != null) {
                try {
                    motor.setPower(0);
                } catch (RuntimeException ignored) {
                    // A fault on one port must not skip the other stop attempts.
                }
            }
        }
    }

    private void show(Controller c) {
        telemetry.addLine("FORWARD / BACKWARD DISTANCE TEST - IMU HOLD");
        telemetry.addData("Status", c.status);
        telemetry.addData("Requested distance", "%+.2f in", c.target);
        telemetry.addData("Encoder distance ESTIMATE", "%+.2f in", c.position);
        telemetry.addData("Remaining (signed)", "%+.2f in", c.target - c.position);
        telemetry.addData("Inches/tick (PROVISIONAL)", "%.8f", INCHES_PER_TICK);
        telemetry.addData("Run time / limit", "%.2f / %.1f s", c.elapsed, c.deadline);
        telemetry.addData("Yaw / maximum change", "%+.1f / %.1f deg", c.yawChange, c.maxYawChange);
        telemetry.addData("Forward / turn command", "%+.3f / %+.3f", c.base, c.turn);
        for (int i = 0; i < motors.length; i++) {
            telemetry.addData(ROLES[i], "%s/%s | delta %+.0f | power %+.3f",
                    PORTS[i], HARDWARE_NAMES[i], (double) c.ticks[i], c.powers[i]);
        }
        if (c.finished()) {
            telemetry.addLine("Motors stopped. Results freeze after 1 second of braking.");
            telemetry.addLine("Measure floor travel from the SAME chassis point; record yaw and deltas.");
            telemetry.addLine("Encoder estimate is not proof of actual distance. STOP when recorded.");
        }
        telemetry.update();
    }

    /** Hardware-free controller, allowing deterministic offline behavior checks. */
    static final class Controller {
        static final double POSITION_TOLERANCE = 0.25;
        static final double HEADING_TOLERANCE = 2.0;
        static final double MAX_YAW = 8.0;
        static final double MAX_BASE = 0.25;
        static final double MIN_BASE = 0.12;
        static final double MAX_TURN = 0.06;
        static final double MAX_MOTOR = MAX_BASE + MAX_TURN;
        final double target, startYaw, deadline;
        final int[] ticks = new int[4];
        final double[] powers = new double[4];
        private final double[] watchStart = {-1, -1, -1, -1};
        private final int[] watchTicks = new int[4];
        private final int[] watchSign = new int[4];
        double position, yawChange, maxYawChange, elapsed, base, turn;
        String status = "MOVING - IMU HOLD";
        private boolean terminal;
        private double lastTime, lastPosition, lastYaw, speed, yawRate, integral;
        private double settledSince = -1;

        Controller(double target, double startYaw) {
            if (!finite(target) || Math.abs(target) < 6 || Math.abs(target) > 36 || !finite(startYaw)) {
                throw new IllegalArgumentException("Target must be +/-6..36 inches and yaw must be valid.");
            }
            this.target = target;
            this.startYaw = startYaw;
            deadline = Math.max(8.0, Math.abs(target) / 2.5 + 4.0);
        }

        boolean finished() {
            return terminal;
        }

        void update(double now, int[] measuredTicks, double yaw) {
            if (terminal) return;
            if (!finite(now) || now < lastTime || !finite(yaw) || measuredTicks == null || measuredTicks.length != 4) {
                end("ABORTED - INVALID SENSOR/TIME");
                return;
            }
            elapsed = now;
            observe(measuredTicks, yaw);
            if (now >= deadline) {
                end("ABORTED - TIME LIMIT");
                return;
            }
            if (Math.abs(yawChange) >= MAX_YAW) {
                end("ABORTED - 8 DEG YAW LIMIT");
                return;
            }
            double dt = now - lastTime;
            if (dt > 0.5) {
                end("ABORTED - CONTROL LOOP DELAY");
                return;
            }
            if (Math.abs(position) > Math.abs(target) + 8) {
                end("ABORTED - EXCESS ENCODER TRAVEL");
                return;
            }
            for (int i = 0; i < 4; i++) {
                if (Math.abs((double) ticks[i]) * INCHES_PER_TICK > Math.abs(target) + 24) {
                    end("ABORTED - EXCESS " + ROLES[i] + " TICKS");
                    return;
                }
            }
            // Check response to PREVIOUS commands before computing new commands.
            if (!checkWheelResponse(now)) return;
            if (dt <= 0) return;
            double alpha = dt / (0.10 + dt);
            speed += alpha * ((position - lastPosition) / dt - speed);
            yawRate += alpha * (wrap(yawChange - lastYaw) / dt - yawRate);
            lastTime = now;
            lastPosition = position;
            lastYaw = yawChange;

            double error = target - position;
            boolean inPosition = Math.abs(error) <= POSITION_TOLERANCE;
            boolean settled = inPosition && Math.abs(yawChange) <= HEADING_TOLERANCE && Math.abs(speed) <= 0.75;
            if (settled) {
                if (settledSince < 0) settledSince = now;
                if (now - settledSince >= 0.35) {
                    end("COMPLETE - ENCODER TARGET REACHED");
                    return;
                }
            } else {
                settledSince = -1;
            }

            if (inPosition) {
                // Brake immediately in the position band; no ramp-down coast command.
                base = 0;
            } else {
                double magnitude = MIN_BASE + (MAX_BASE - MIN_BASE) * Math.min(1.0, Math.abs(error) / 6.0);
                double desired = Math.copySign(magnitude, error);
                if (base * desired < 0) base = 0;
                base += clip(desired - base, -0.50 * dt, 0.50 * dt);
            }

            // Positive turn is CCW: left side slower, right side faster.
            // yawChange positive (left) therefore calls for NEGATIVE correction.
            double rawTurn = -0.018 * yawChange - 0.0015 * yawRate + integral;
            double addition = -0.006 * yawChange * dt;
            if (inPosition && Math.abs(yawChange) <= HEADING_TOLERANCE) {
                integral = 0;
                turn = 0;
            } else {
                if (Math.abs(rawTurn) < MAX_TURN || rawTurn * addition < 0) {
                    integral = clip(integral + addition, -0.025, 0.025);
                }
                turn = clip(-0.018 * yawChange - 0.0015 * yawRate + integral, -MAX_TURN, MAX_TURN);
            }
            powers[0] = powers[1] = clip(base - turn, -MAX_MOTOR, MAX_MOTOR);
            powers[2] = powers[3] = clip(base + turn, -MAX_MOTOR, MAX_MOTOR);
            status = inPosition ? "BRAKING / SETTLING" : "MOVING - IMU HOLD";
        }

        private void observe(int[] measuredTicks, double yaw) {
            position = 0;
            for (int i = 0; i < 4; i++) {
                ticks[i] = measuredTicks[i];
                position += ticks[i] / 4.0 * INCHES_PER_TICK;
            }
            yawChange = wrap(yaw - startYaw);
            maxYawChange = Math.max(maxYawChange, Math.abs(yawChange));
        }

        private boolean checkWheelResponse(double now) {
            for (int i = 0; i < 4; i++) {
                int sign = Math.abs(powers[i]) >= 0.10 ? (powers[i] > 0 ? 1 : -1) : 0;
                if (sign == 0) {
                    watchStart[i] = -1;
                    watchSign[i] = 0;
                } else if (watchStart[i] < 0 || sign != watchSign[i]) {
                    watchStart[i] = now;
                    watchTicks[i] = ticks[i];
                    watchSign[i] = sign;
                } else if (now - watchStart[i] >= 0.75) {
                    double progress = sign * ((double) ticks[i] - watchTicks[i]);
                    if (progress < -5) {
                        end("ABORTED - " + ROLES[i] + " ENCODER SIGN");
                        return false;
                    }
                    if (progress < 5) {
                        end("ABORTED - " + ROLES[i] + " NO ENCODER PROGRESS");
                        return false;
                    }
                    watchStart[i] = now;
                    watchTicks[i] = ticks[i];
                }
            }
            return true;
        }

        void captureStoppedReading(int[] measuredTicks, double yaw) {
            if (!terminal) return;
            if (measuredTicks == null || measuredTicks.length != 4 || !finite(yaw)) {
                status = "ABORTED - FINAL SENSOR READ INVALID";
                return;
            }
            observe(measuredTicks, yaw);
            if (status.startsWith("COMPLETE") && (Math.abs(target - position) > POSITION_TOLERANCE
                    || Math.abs(yawChange) > HEADING_TOLERANCE)) {
                status = "STOPPED - MOVED OUTSIDE TOLERANCE AFTER BRAKING";
            }
        }

        void cancel() {
            if (!terminal) end("STOPPED - CANCELLED");
        }

        private void end(String reason) {
            terminal = true;
            status = reason;
            base = turn = 0;
            for (int i = 0; i < powers.length; i++) powers[i] = 0;
        }

        static double wrap(double degrees) {
            double result = degrees % 360.0;
            if (result > 180) result -= 360;
            if (result < -180) result += 360;
            return result;
        }

        private static boolean finite(double value) {
            return !Double.isNaN(value) && !Double.isInfinite(value);
        }

        private static double clip(double value, double minimum, double maximum) {
            return Math.max(minimum, Math.min(maximum, value));
        }
    }
}
