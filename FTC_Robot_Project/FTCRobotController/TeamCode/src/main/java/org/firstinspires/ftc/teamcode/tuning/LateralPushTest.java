package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.Encoder;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

import java.util.List;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/**
 * Powered strafe calibration using four drive encoders and IMU heading hold.
 * Replace tuning/LateralPushTest.java. No shared helper file is required.
 * Select Autonomous -> Robot - Strafe IMU Test V6.
 *
 * START performs two small turn probes to learn motor-to-yaw response. Once
 * READY appears, square the robot up and mark its position. Release A and B,
 * then press A for LEFT or B for RIGHT (viewed from behind toward the forks).
 * Fresh encoder counts and heading are captured only after this selection.
 * The robot strafes once for eight seconds with power ramps, brakes, then
 * freezes results. STOP and exceptions command zero power in every phase.
 * V6 ramps to 50% base power and limits every motor command to 60%.
 * It holds heading while requesting a pure sideways wheel pattern. Forward
 * encoder drift is reported for diagnosis, not fed back into motor power.
 * Encoder drift is only an estimate; wheel slip and wheel configuration can
 * cause it to differ from actual field movement. Measure the floor movement.
 * If any wheel encoder barely changes during a 0.75-second high-power window,
 * the test stops early and identifies the wheel(s). This detects low encoder
 * motion; it cannot detect a chassis held in place while the wheels spin.
 *
 * Measure sideways distance and any forward/backward drift from the same
 * fixed frame point. LATERAL ticks are adjusted for the selected direction:
 * left = (-FL + BL + FR - BR)/4; right uses its negative. Expect positive ticks
 * when moving in the requested direction with the configured encoder signs.
 * lateralInPerTick = measured sideways inches / LATERAL ticks.
 * FORWARD drift ticks are a separate diagnostic, not the lateral denominator.
 * No motor directions, calibration constants or encoder counts are reset.
 *
 * Uses the motor names, directions, encoder wrappers and IMU mounting already
 * in MecanumDrive. Requires its four-drive-encoder DriveLocalizer. This timed
 * test needs no calibrated scales, feedforward or trajectory controller gains.
 * Heading correction alone cannot correct forward/backward translation drift.
 * Physical testing is still required for the strafing gains. The learned sign
 * applies to this test and does not validate the main drive's IMU orientation.
 */
@Disabled // Keep available for drive-encoder calibration.
@Autonomous(name = "Robot - Strafe IMU Test V6", group = "Team")
public class LateralPushTest extends LinearOpMode {
    private static final double TEST_POWER = 0.50;
    private static final double DRIVE_SECONDS = 8.0;
    private static final double RAMP_SECONDS = 0.50;
    private static final double SETTLE_SECONDS = 1.0;
    private static final double MAX_MOTOR_POWER = 0.60;
    private static final double MOTION_MIN_POWER = 0.25;
    private static final double MOTION_WINDOW_SECONDS = 0.75;
    private static final long MOTION_MIN_TICKS = 5;

    // Power per degree, power per degree-second, and power per degree/second.
    private static final double HEADING_KP = 0.030;
    private static final double HEADING_KI = 0.010;
    private static final double HEADING_KD = 0.0015;
    private static final double MAX_INTEGRAL_POWER = 0.050;
    private static final double MAX_TURN_POWER = 0.10;
    private static final double RATE_FILTER_SECONDS = 0.10;
    private static final double ABORT_YAW_DEGREES = 8.0;
    private static final double REVIEW_YAW_DEGREES = 2.0;

    private static final double PROBE_POWER = 0.14;
    private static final double PROBE_RAMP_SECONDS = 0.20;
    private static final double PROBE_MAX_SECONDS = 0.65;
    private static final double PROBE_TARGET_DEGREES = 2.0;
    private static final double PROBE_MIN_DEGREES = 0.8;
    private static final double PROBE_MAX_DEGREES = 6.0;
    private static final double PROBE_SETTLE_SECONDS = 0.40;

    private static final String[] NAMES = {
            "frontLeft", "backLeft", "frontRight", "backRight"
    };
    private DcMotorEx[] motors;
    private double positiveProbeYaw;
    private double negativeProbeYaw;
    private int turnResponseSign;
    private int strafeDirection = 1;
    private double peakBasePower;
    private double peakMotorPower;
    private String slowWheelNames;

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0), false);
            motors = new DcMotorEx[]{
                    drive.leftFront, drive.leftBack, drive.rightFront, drive.rightBack
            };
            for (DcMotorEx motor : motors) {
                motor.setPower(0);
                motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
                motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            if (!(drive.localizer instanceof MecanumDrive.DriveLocalizer)) {
                throw new IllegalStateException(
                        "This test requires the four-drive-encoder DriveLocalizer in MecanumDrive.");
            }
            MecanumDrive.DriveLocalizer localizer =
                    (MecanumDrive.DriveLocalizer) drive.localizer;
            Encoder[] encoders = {
                    localizer.leftFront, localizer.leftBack,
                    localizer.rightFront, localizer.rightBack
            };
            List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
            IMU imu = drive.lazyImu.get();
            telemetry.setMsTransmissionInterval(100);

            while (opModeInInit()) {
                telemetry.addLine("STRAFE TEST - IMU HEADING HOLD V6");
                telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
                telemetry.addLine("Front = open forks. Place the robot on the floor.");
                telemetry.addLine("START makes two small turn checks, then stops and waits.");
                telemetry.addLine("After the checks: mark position. A = LEFT, B = RIGHT on gamepad 1.");
                telemetry.addLine("Strafes up to 8 seconds at 50% base. Allow plenty of room.");
                telemetry.addData("Current yaw", "%+.1f deg", readYaw(imu));
                telemetry.update();
                sleep(30);
            }
            waitForStart();
            if (isStopRequested()) return;

            positiveProbeYaw = runTurnProbe(imu, 1);
            if (!opModeIsActive()) return;
            if (validProbe(positiveProbeYaw)) {
                negativeProbeYaw = runTurnProbe(imu, -1);
            } else {
                negativeProbeYaw = Double.NaN;
            }
            if (!opModeIsActive()) return;
            turnResponseSign = inferTurnResponseSign(positiveProbeYaw, negativeProbeYaw);
            if (turnResponseSign == 0) {
                showProbeFailure();
                return;
            }
            if (!waitForMeasurementStart(imu)) return;

            // Exclude all probe motion and any manual repositioning from the test.
            int[] start = readPositions(encoders, hubs);
            double startYaw = readYaw(imu);
            double yawChange = 0;
            double maxYawChange = 0;
            double maxTurnPower = 0;
            String abortReason = null;
            peakBasePower = 0;
            peakMotorPower = 0;
            slowWheelNames = null;
            MotionMonitor motionMonitor = new MotionMonitor(start);
            HeadingController controller = new HeadingController(turnResponseSign);
            ElapsedTime timer = new ElapsedTime();
            double lastTime = 0;

            try {
                while (opModeIsActive()) {
                    double elapsed = timer.seconds();
                    if (elapsed >= DRIVE_SECONDS) break;
                    // Validate yaw before issuing the next command.
                    yawChange = wrapDegrees(readYaw(imu) - startYaw);
                    maxYawChange = Math.max(maxYawChange, Math.abs(yawChange));
                    if (Math.abs(yawChange) >= ABORT_YAW_DEGREES) {
                        abortReason = "8 DEG YAW LIMIT";
                        break;
                    }

                    double base = rampedPower(elapsed);
                    int[] position = readPositions(encoders, hubs);
                    String slow = motionMonitor.update(elapsed, base, position);
                    if (slow != null) {
                        slowWheelNames = slow;
                        abortReason = "LOW WHEEL MOTION";
                        break;
                    }
                    double turn = controller.update(yawChange, base, elapsed - lastTime);
                    lastTime = elapsed;
                    maxTurnPower = Math.max(maxTurnPower, Math.abs(turn));
                    // Use the TeleOp strafe pattern with bounded heading correction.
                    double[] powers = strafePowers(strafeDirection * base, turn);
                    peakBasePower = Math.max(peakBasePower, base);
                    for (int i = 0; i < motors.length; i++) {
                        peakMotorPower = Math.max(peakMotorPower, Math.abs(powers[i]));
                        motors[i].setPower(powers[i]);
                    }

                    showReadings(start, position, "MOVING - IMU HOLD",
                            yawChange, maxYawChange, base, turn,
                            maxTurnPower, elapsed, false);
                    sleep(20);
                }
            } finally {
                stopMotors();
            }
            double runSeconds = timer.seconds();
            if (!opModeIsActive()) return;

            // Include braking motion in the final counts and maximum yaw reading.
            ElapsedTime settleTimer = new ElapsedTime();
            while (opModeIsActive() && settleTimer.seconds() < SETTLE_SECONDS) {
                yawChange = wrapDegrees(readYaw(imu) - startYaw);
                maxYawChange = Math.max(maxYawChange, Math.abs(yawChange));
                sleep(20);
            }
            if (!opModeIsActive()) return;

            int[] finish = readPositions(encoders, hubs);
            yawChange = wrapDegrees(readYaw(imu) - startYaw);
            maxYawChange = Math.max(maxYawChange, Math.abs(yawChange));
            String status = abortReason != null ? "ABORTED - " + abortReason : "STOPPED - MEASURE";
            while (opModeIsActive()) {
                showReadings(start, finish, status, yawChange, maxYawChange,
                        0, 0, maxTurnPower, runSeconds, true);
                sleep(100);
            }
        } finally {
            stopMotors();
        }
    }

    /** Positive probe command: left motors backward, right motors forward. */
    private double runTurnProbe(IMU imu, int commandSign) throws InterruptedException {
        double startYaw = readYaw(imu);
        double response = 0;
        boolean excessiveYaw = false;
        ElapsedTime timer = new ElapsedTime();
        try {
            while (opModeIsActive() && timer.seconds() < PROBE_MAX_SECONDS) {
                response = wrapDegrees(readYaw(imu) - startYaw);
                if (Math.abs(response) >= PROBE_MAX_DEGREES) {
                    excessiveYaw = true;
                    break;
                }
                if (Math.abs(response) >= PROBE_TARGET_DEGREES) break;
                double ramp = Math.min(1, timer.seconds() / PROBE_RAMP_SECONDS);
                double turn = commandSign * PROBE_POWER * ramp;
                setSidePowers(-turn, turn);
                telemetry.addLine("STRAFE TEST - IMU HEADING HOLD V6");
                telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
                telemetry.addData("Status", commandSign > 0 ? "TURN CHECK 1 OF 2" : "TURN CHECK 2 OF 2");
                telemetry.addData("Probe yaw response", "%+.1f deg", response);
                telemetry.addLine("Brief turn check. Strafe measurement has not started.");
                telemetry.update();
                sleep(20);
            }
        } finally {
            stopMotors();
        }
        ElapsedTime settleTimer = new ElapsedTime();
        while (opModeIsActive() && settleTimer.seconds() < PROBE_SETTLE_SECONDS) {
            response = wrapDegrees(readYaw(imu) - startYaw);
            if (Math.abs(response) >= PROBE_MAX_DEGREES) excessiveYaw = true;
            sleep(20);
        }
        response = wrapDegrees(readYaw(imu) - startYaw);
        if (Math.abs(response) >= PROBE_MAX_DEGREES) excessiveYaw = true;
        return excessiveYaw ? Double.NaN : response;
    }

    private boolean waitForMeasurementStart(IMU imu) throws InterruptedException {
        stopMotors();
        boolean buttonsReleased = false;
        while (opModeIsActive()) {
            boolean a = gamepad1.a;
            boolean b = gamepad1.b;
            if (!a && !b) buttonsReleased = true;
            if (a && b) buttonsReleased = false;
            if (buttonsReleased && (a ^ b)) {
                strafeDirection = a ? 1 : -1;
                return true;
            }
            telemetry.addLine("STRAFE TEST - IMU HEADING HOLD V6");
            telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
            telemetry.addLine("READY - ALL DRIVE MOTORS STOPPED");
            showProbeReadings();
            telemetry.addLine("Square up the robot and mark the starting point now.");
            telemetry.addLine("Keep still. Release A/B, then A = LEFT or B = RIGHT for up to 8 seconds.");
            telemetry.addLine("Power ramps to 50%; low wheel motion stops the test early.");
            telemetry.addData("Current yaw", "%+.1f deg", readYaw(imu));
            telemetry.update();
            sleep(30);
        }
        return false;
    }

    private void showProbeFailure() throws InterruptedException {
        stopMotors();
        while (opModeIsActive()) {
            telemetry.addLine("STRAFE TEST - IMU HEADING HOLD V6");
            telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
            telemetry.addLine("STEERING CHECK FAILED - STRAFE RUN CANCELLED");
            showProbeReadings();
            telemetry.addLine("Two opposite commands must give clear opposite yaw responses.");
            telemetry.addLine("Check that wheels touch the floor and the IMU responds to turning.");
            telemetry.addLine("Send this screen. Press STOP to end.");
            telemetry.update();
            sleep(100);
        }
    }

    private void showProbeReadings() {
        telemetry.addData("Probe yaw (+ / - command)", "%+.1f / %+.1f deg",
                positiveProbeYaw, negativeProbeYaw);
        telemetry.addData("Measured yaw response sign", "%+d", turnResponseSign);
    }

    private void setSidePowers(double left, double right) {
        motors[0].setPower(left);
        motors[1].setPower(left);
        motors[2].setPower(right);
        motors[3].setPower(right);
    }

    // Motor/encoder order is FL, BL, FR, BR. Positive sideways requests LEFT.
    static double[] strafePowers(double sideways, double turn) {
        double[] powers = {-sideways - turn, sideways - turn,
                sideways + turn, -sideways + turn};
        double largest = MAX_MOTOR_POWER;
        for (double power : powers) largest = Math.max(largest, Math.abs(power));
        double scale = MAX_MOTOR_POWER / largest;
        for (int i = 0; i < powers.length; i++) powers[i] *= scale;
        return powers;
    }

    static double lateralTicks(long[] delta, int direction) {
        return direction * (-delta[0] + delta[1] + delta[2] - delta[3]) / 4.0;
    }

    static double forwardTicks(long[] delta) {
        return (delta[0] + delta[1] + delta[2] + delta[3]) / 4.0;
    }

    /** Watches each wheel independently after the startup power ramp. */
    static final class MotionMonitor {
        private final int[] baseline;
        private double windowStart;

        MotionMonitor(int[] initialPosition) {
            baseline = initialPosition.clone();
        }

        // Null means no fault. Otherwise returns names of wheels with low motion.
        String update(double seconds, double basePower, int[] position) {
            if (basePower < MOTION_MIN_POWER) {
                reset(seconds, position);
                return null;
            }
            if (seconds - windowStart < MOTION_WINDOW_SECONDS) return null;
            StringBuilder slow = new StringBuilder();
            for (int i = 0; i < position.length; i++) {
                if (Math.abs((long) position[i] - baseline[i]) < MOTION_MIN_TICKS) {
                    if (slow.length() > 0) slow.append(", ");
                    slow.append(NAMES[i]);
                }
            }
            reset(seconds, position);
            return slow.length() == 0 ? null : slow.toString();
        }

        private void reset(double seconds, int[] position) {
            System.arraycopy(position, 0, baseline, 0, baseline.length);
            windowStart = seconds;
        }
    }

    static int inferTurnResponseSign(double positiveResponse, double negativeResponse) {
        if (!validProbe(positiveResponse) || !validProbe(negativeResponse)
                || Math.signum(positiveResponse) == Math.signum(negativeResponse)) return 0;
        return positiveResponse > 0 ? 1 : -1;
    }

    private static boolean validProbe(double response) {
        return !Double.isNaN(response) && !Double.isInfinite(response)
                && Math.abs(response) >= PROBE_MIN_DEGREES
                && Math.abs(response) < PROBE_MAX_DEGREES;
    }

    /** PI feedback with filtered yaw-rate damping and integral anti-windup. */
    static final class HeadingController {
        private final int responseSign;
        private double integralPower;
        private double previousYaw;
        private double filteredYawRate;

        HeadingController(int responseSign) {
            if (responseSign != 1 && responseSign != -1) {
                throw new IllegalArgumentException("Steering response must be verified before driving.");
            }
            this.responseSign = responseSign;
        }

        double update(double yawChange, double basePower, double dt) {
            if (dt > 0) {
                double yawRate = wrapDegrees(yawChange - previousYaw) / dt;
                double alpha = dt / (RATE_FILTER_SECONDS + dt);
                filteredYawRate += alpha * (yawRate - filteredYawRate);
            }
            previousYaw = yawChange;

            // Fade steering with the ramp and preserve the strafe motor signs.
            double limit = Math.min(MAX_TURN_POWER, basePower * 0.5);
            if (limit <= 0) {
                integralPower = 0;
                return 0;
            }
            double error = -yawChange;
            double pd = HEADING_KP * error - HEADING_KD * filteredYawRate;
            if (basePower >= TEST_POWER * 0.75 && dt > 0) {
                double candidateIntegral = clip(integralPower + HEADING_KI * error * dt,
                        -MAX_INTEGRAL_POWER, MAX_INTEGRAL_POWER);
                double candidate = pd + candidateIntegral;
                // Integrate only when unsaturated, or when unwinding saturation.
                if (Math.abs(candidate) <= limit
                        || (candidate > limit && error < 0)
                        || (candidate < -limit && error > 0)) {
                    integralPower = candidateIntegral;
                }
            }
            return responseSign * clip(pd + integralPower, -limit, limit);
        }
    }

    static double rampedPower(double elapsed) {
        double rampUp = elapsed / RAMP_SECONDS;
        double rampDown = (DRIVE_SECONDS - elapsed) / RAMP_SECONDS;
        return TEST_POWER * clip(Math.min(rampUp, rampDown), 0, 1);
    }

    static double wrapDegrees(double degrees) {
        double radians = Math.toRadians(degrees);
        return Math.toDegrees(Math.atan2(Math.sin(radians), Math.cos(radians)));
    }

    private static double clip(double value, double low, double high) {
        return Math.max(low, Math.min(high, value));
    }

    private static double readYaw(IMU imu) {
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        if (Double.isNaN(yaw) || Double.isInfinite(yaw)) {
            throw new IllegalStateException("IMU returned an invalid yaw. Test stopped.");
        }
        return yaw;
    }

    private static int[] readPositions(Encoder[] encoders, List<LynxModule> hubs) {
        for (LynxModule hub : hubs) hub.clearBulkCache();
        int[] positions = new int[encoders.length];
        for (int i = 0; i < encoders.length; i++) {
            positions[i] = encoders[i].getPositionAndVelocity().position;
        }
        return positions;
    }

    private void showReadings(int[] start, int[] position, String status,
                              double yaw, double maxYaw, double basePower,
                              double turnPower, double maxTurn,
                              double seconds, boolean finished) {
        telemetry.addLine("STRAFE TEST - IMU HEADING HOLD V6");
        telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
        long[] delta = new long[position.length];
        for (int i = 0; i < position.length; i++) {
            delta[i] = (long) position[i] - start[i];
            telemetry.addData(NAMES[i] + " DELTA", "%+d", delta[i]);
        }
        double lateral = lateralTicks(delta, strafeDirection);
        telemetry.addData("LATERAL ticks (selected direction)", "%.2f", lateral);
        telemetry.addData("FORWARD drift ticks", "%+.2f", forwardTicks(delta));
        telemetry.addData("Requested direction", strafeDirection > 0 ? "LEFT" : "RIGHT");
        telemetry.addData("Final/current yaw change", "%+.1f deg", yaw);
        telemetry.addData("Maximum yaw change", "%.1f deg", maxYaw);
        telemetry.addData("Status", status);
        if (slowWheelNames != null) telemetry.addData("Low-motion wheels", slowWheelNames);
        telemetry.addData("Powered run time", "%.2f s", seconds);
        telemetry.addData("Base / turn power", "%.3f / %+.3f", basePower, turnPower);
        telemetry.addData("Peak base / motor power", "%.3f / %.3f", peakBasePower, peakMotorPower);
        telemetry.addData("Maximum correction", "%.3f", maxTurn);
        showProbeReadings();
        if (finished) {
            if (slowWheelNames != null) {
                telemetry.addLine("Very little encoder motion despite test power. Check wheel drag and drive setup.");
                telemetry.addLine("Run ended early; send these results before changing power again.");
            } else if (status.startsWith("ABORTED")) {
                telemetry.addLine("Run ended early. Check IMU orientation and steering direction.");
            } else if (lateral <= 0) {
                telemetry.addLine("Unexpected lateral tick sign. Send results before using the scale.");
            } else if (maxYaw > REVIEW_YAW_DEGREES) {
                telemetry.addLine("Heading still drifted. Send results before finalizing scale.");
            } else {
                telemetry.addLine("Measure actual SIDEWAYS distance from the same frame point.");
            }
            telemetry.addLine("Record sideways distance, forward/backward drift, and these readings.");
            telemetry.addLine("Results are frozen. Press STOP when finished recording.");
        }
        telemetry.update();
    }

    private void stopMotors() {
        if (motors == null) return;
        for (DcMotorEx motor : motors) {
            try {
                motor.setPower(0);
            } catch (RuntimeException e) {
                // Still attempt every other motor if one stop command fails.
                telemetry.addData("Motor stop error", e.toString());
            }
        }
    }
}
