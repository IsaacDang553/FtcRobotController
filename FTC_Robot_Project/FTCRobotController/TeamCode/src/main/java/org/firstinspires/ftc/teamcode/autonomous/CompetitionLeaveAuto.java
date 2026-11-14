package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

/**
 * BIOBUZZ movement-only autonomous: drive straight away from one perimeter wall,
 * then stop and remain stopped. Intended achievement: LEAVE (3 points), provided
 * the real robot is clear of the perimeter at the end of AUTO. No score is sensed.
 *
 * Default = 12 inches FORWARD, zero delay. INIT only: UP/DOWN changes distance
 * in 2-inch steps from 6..18; LEFT/RIGHT changes start delay in 0.5-second steps
 * from 0..5 seconds. START locks settings and runs once; no A press or turn probe.
 *
 * Start with the REAR against exactly ONE wall, open forks pointing straight
 * into clear space. Confirm a legal starting location with your alliance partner.
 * The same relative-forward move works for RED and BLUE; physically reorient
 * the robot on each side. Do not flip motor directions for the blue alliance.
 *
 * Uses drive encoders + the Control Hub IMU only. All wheel commands are forward
 * or zero; bounded heading feedback adjusts the side powers during translation.
 * No strafe, planned turn, reverse correction, intake, launcher, loader or camera.
 *
 * Requires physical wheel-map/direction and IMU sign checks before floor use.
 * The scale 11 / 436.75 inches/tick is provisional. Counts cannot prove wall
 * clearance, actual distance, traction or obstacle avoidance. Verify five repeat
 * exits from the actual starting setup before match use. See COMPETITION_LEAVE.md.
 */
@Autonomous(name = "Competition - Leave Wall", group = "Team")
public class CompetitionLeaveAuto extends LinearOpMode {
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

            double distance = 12.0, delay = 0.0;
            boolean oldUp = false, oldDown = false, oldLeft = false, oldRight = false;
            while (opModeInInit()) {
                boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
                boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
                if (up && !oldUp && !down) distance = Math.min(18.0, distance + 2.0);
                if (down && !oldDown && !up) distance = Math.max(6.0, distance - 2.0);
                if (right && !oldRight && !left) delay = Math.min(5.0, delay + 0.5);
                if (left && !oldLeft && !right) delay = Math.max(0.0, delay - 0.5);
                oldUp = up; oldDown = down; oldLeft = left; oldRight = right;
                telemetry.addLine("COMPETITION - LEAVE WALL (BIOBUZZ)");
                telemetry.addData("Forward distance / delay", "%.0f in / %.1f s", distance, delay);
                telemetry.addLine("INIT: UP/DOWN = distance; LEFT/RIGHT = delay.");
                telemetry.addLine("REAR at ONE wall. Open forks point straight into clear space.");
                telemetry.addLine("Same relative-forward move for both alliances. Verify wheel map first.");
                telemetry.addLine("IMU: manual left turn must increase yaw. Logo RIGHT / USB DOWN.");
                telemetry.addLine("START runs once. No gamepad commands are used during AUTO.");
                telemetry.addLine("LEAVE needs actual wall clearance at end of AUTO; no score is sensed.");
                telemetry.addData("Yaw", "%+.1f deg", readYaw(imu));
                telemetry.update();
                sleep(30);
            }
            waitForStart();
            if (isStopRequested()) return;
            ElapsedTime autoTimer = new ElapsedTime();
            while (opModeIsActive() && autoTimer.seconds() < delay) {
                telemetry.addData("Status", "WAITING - motors stopped");
                telemetry.addData("Delay remaining", "%.1f s", Math.max(0, delay - autoTimer.seconds()));
                telemetry.update();
                sleep(20);
            }
            if (!opModeIsActive()) return;

            int[] start = readPositions(hubs);
            Controller controller = new Controller(distance, readYaw(imu));
            ElapsedTime timer = new ElapsedTime();
            while (opModeIsActive() && !controller.finished()) {
                int[] delta = deltas(readPositions(hubs), start);
                double yaw = readYaw(imu);
                if (autoTimer.seconds() >= 25.0) controller.end("ABORTED - MATCH TIME LIMIT");
                else controller.update(timer.seconds(), delta, yaw);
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
        telemetry.addLine("COMPETITION - LEAVE WALL / IMU HOLD");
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
            telemetry.addLine("Verify actual wall clearance. Encoder target is not a score confirmation.");
            telemetry.addLine("Remain stopped through AUTO. No route restart or position correction.");
        }
        telemetry.update();
    }

    /** Hardware-free, forward-only controller for deterministic offline checks. */
    static final class Controller {
        static final double MAX_YAW = 8.0;
        static final double MAX_BASE = 0.20;
        static final double MIN_BASE = 0.12;
        static final double MAX_TURN = 0.06;
        static final double MAX_MOTOR = MAX_BASE + MAX_TURN;
        final double target, startYaw, deadline;
        final int[] ticks = new int[4];
        final double[] powers = new double[4];
        private final double[] watchStart = {-1, -1, -1, -1};
        private final int[] watchTicks = new int[4];
        double position, yawChange, maxYawChange, elapsed, base, turn;
        String status = "MOVING FORWARD - IMU HOLD";
        private boolean terminal;
        private double lastTime, lastYaw, yawRate, integral;

        Controller(double target, double startYaw) {
            if (!finite(target) || target < 6 || target > 18 || !finite(startYaw)) {
                throw new IllegalArgumentException("Forward target must be 6..18 inches and yaw must be valid.");
            }
            this.target = target;
            this.startYaw = startYaw;
            deadline = Math.max(8.0, target / 2.5 + 4.0);
        }

        boolean finished() { return terminal; }

        void update(double now, int[] measuredTicks, double yaw) {
            if (terminal) return;
            if (!finite(now) || now < lastTime || !finite(yaw) || measuredTicks == null || measuredTicks.length != 4) {
                end("ABORTED - INVALID SENSOR/TIME");
                return;
            }
            elapsed = now;
            observe(measuredTicks, yaw);
            if (now >= deadline) { end("ABORTED - TIME LIMIT"); return; }
            if (Math.abs(yawChange) >= MAX_YAW) { end("ABORTED - 8 DEG YAW LIMIT"); return; }
            double dt = now - lastTime;
            if (dt > 0.5) { end("ABORTED - CONTROL LOOP DELAY"); return; }
            if (position < -1.0) { end("ABORTED - BACKWARD ENCODER PROGRESS"); return; }
            if (position > target + 8) { end("ABORTED - EXCESS ENCODER TRAVEL"); return; }
            for (int i = 0; i < 4; i++) {
                if (Math.abs((double) ticks[i]) * INCHES_PER_TICK > target + 24) {
                    end("ABORTED - EXCESS " + ROLES[i] + " TICKS"); return;
                }
            }
            if (!checkWheelResponse(now)) return;
            // A leave-wall route needs clearance, not a precise final pose. Stop
            // on the first target crossing and NEVER reverse or steer afterward.
            if (position >= target) { end("STOPPED - ENCODER TARGET REACHED"); return; }
            if (dt <= 0) return;
            double alpha = dt / (0.10 + dt);
            yawRate += alpha * (wrap(yawChange - lastYaw) / dt - yawRate);
            lastTime = now;
            lastYaw = yawChange;

            double desired = MIN_BASE + (MAX_BASE - MIN_BASE) * Math.min(1.0, (target - position) / 6.0);
            base += clip(desired - base, -0.50 * dt, 0.50 * dt);
            // Cap steering by current base power, so neither side can reverse
            // even during ramp-up. Positive turn is CCW, left slower/right faster.
            double limit = Math.min(MAX_TURN, base * 0.5);
            double rawTurn = -0.018 * yawChange - 0.0015 * yawRate + integral;
            double addition = -0.006 * yawChange * dt;
            if (Math.abs(rawTurn) < limit || rawTurn * addition < 0) {
                integral = clip(integral + addition, -0.025, 0.025);
            }
            turn = clip(-0.018 * yawChange - 0.0015 * yawRate + integral, -limit, limit);
            powers[0] = powers[1] = clip(base - turn, 0, MAX_MOTOR);
            powers[2] = powers[3] = clip(base + turn, 0, MAX_MOTOR);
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
                if (powers[i] < 0.10) {
                    watchStart[i] = -1;
                } else if (watchStart[i] < 0) {
                    watchStart[i] = now;
                    watchTicks[i] = ticks[i];
                } else if (now - watchStart[i] >= 0.75) {
                    double progress = (double) ticks[i] - watchTicks[i];
                    if (progress < -5) { end("ABORTED - " + ROLES[i] + " ENCODER SIGN"); return false; }
                    if (progress < 5) { end("ABORTED - " + ROLES[i] + " NO ENCODER PROGRESS"); return false; }
                    watchStart[i] = now;
                    watchTicks[i] = ticks[i];
                }
            }
            return true;
        }

        void captureStoppedReading(int[] measuredTicks, double yaw) {
            if (!terminal) return;
            if (measuredTicks == null || measuredTicks.length != 4 || !finite(yaw)) {
                status = "ABORTED - FINAL SENSOR READ INVALID"; return;
            }
            observe(measuredTicks, yaw);
            if (status.startsWith("STOPPED - ENCODER") && Math.abs(yawChange) >= MAX_YAW) {
                status = "STOPPED - REVIEW YAW AFTER BRAKING";
            }
        }

        void cancel() { if (!terminal) end("STOPPED - CANCELLED"); }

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

        private static boolean finite(double value) { return !Double.isNaN(value) && !Double.isInfinite(value); }
        private static double clip(double value, double minimum, double maximum) {
            return Math.max(minimum, Math.min(maximum, value));
        }
    }
}
