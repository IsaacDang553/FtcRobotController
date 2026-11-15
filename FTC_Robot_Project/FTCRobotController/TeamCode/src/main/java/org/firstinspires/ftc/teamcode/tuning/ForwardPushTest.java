package org.firstinspires.ftc.teamcode.tuning;

import org.firstinspires.ftc.teamcode.MecanumDrive;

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

/**
 * Powered forward measurement with IMU heading hold. No helper file is needed.
 * Place this file in the tuning package beside LateralPushTest.java.
 * Select Autonomous -> Robot - Forward IMU Test V2.
 *
 * Uses the tested motor directions, encoder signs and IMU mounting already in
 * MecanumDrive. Front is the open fork end. Requires its DriveLocalizer.
 * No calibrated distance scale, feedforward or trajectory gains are needed.
 *
 * START performs two small, bounded turn checks to measure the sign of the
 * motor-to-yaw response. Then all motors stop and the program waits for A.
 * Mark the starting position AFTER these checks. A captures fresh encoder counts
 * and heading, then starts one three-second forward run. Results freeze after
 * braking. STOP and exceptions command zero power in every phase.
 *
 * Measure actual forward distance from the same chassis reference point.
 * For a straight run: inPerTick = measured inches / mean signed encoder ticks.
 * No 11- or 24-inch distance is assumed; this file does not change inPerTick.
 * Gains below are starting values requiring a physical test on your robot.
 * Heading hold controls rotation; it cannot detect or correct sideways drift.
 * The learned sign applies only to this test. It does not validate or change
 * MecanumDrive's IMU mounting orientation for later Road Runner trajectories.
 */
@Disabled // Keep available for drive-encoder calibration.
@Autonomous(name = "Robot - Forward IMU Test V2", group = "Team")
public class ForwardPushTest extends LinearOpMode {
    private static final double TEST_POWER = 0.15;
    private static final double DRIVE_SECONDS = 3.0;
    private static final double RAMP_SECONDS = 0.35;
    private static final double SETTLE_SECONDS = 1.0;

    // Power per degree, power per degree-second, and power per degree/second.
    private static final double HEADING_KP = 0.018;
    private static final double HEADING_KI = 0.006;
    private static final double HEADING_KD = 0.0015;
    private static final double MAX_INTEGRAL_POWER = 0.025;
    private static final double MAX_TURN_POWER = 0.06;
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
                telemetry.addLine("FORWARD TEST - IMU HEADING HOLD V2");
                telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
                telemetry.addLine("Front = open forks. Place the robot on the floor.");
                telemetry.addLine("START makes two small turn checks, then stops and waits.");
                telemetry.addLine("After the checks: mark your starting point, then press A to drive.");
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
            boolean aborted = false;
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
                        aborted = true;
                        break;
                    }

                    double base = rampedPower(elapsed);
                    double turn = controller.update(yawChange, base, elapsed - lastTime);
                    lastTime = elapsed;
                    maxTurnPower = Math.max(maxTurnPower, Math.abs(turn));

                    // The controller maps correction to the measured yaw response.
                    double leftPower = base - turn;
                    double rightPower = base + turn;
                    setSidePowers(leftPower, rightPower);

                    showReadings(start, readPositions(encoders, hubs), "MOVING - IMU HOLD",
                            yawChange, maxYawChange, leftPower, rightPower,
                            turn, maxTurnPower, elapsed, false);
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
            String status = aborted ? "ABORTED - 8 DEG YAW LIMIT" : "STOPPED - MEASURE";
            while (opModeIsActive()) {
                showReadings(start, finish, status, yawChange, maxYawChange,
                        0, 0, 0, maxTurnPower, runSeconds, true);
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
                telemetry.addLine("FORWARD TEST - IMU HEADING HOLD V2");
                telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
                telemetry.addData("Status", commandSign > 0 ? "TURN CHECK 1 OF 2" : "TURN CHECK 2 OF 2");
                telemetry.addData("Probe yaw response", "%+.1f deg", response);
                telemetry.addLine("Brief turn check. Forward measurement has not started.");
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
        boolean aReleased = false;
        while (opModeIsActive()) {
            if (!gamepad1.a) aReleased = true;
            if (aReleased && gamepad1.a) return true;
            telemetry.addLine("FORWARD TEST - IMU HEADING HOLD V2");
            telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
            telemetry.addLine("READY - ALL DRIVE MOTORS STOPPED");
            showProbeReadings();
            telemetry.addLine("Square up the robot and mark the starting point now.");
            telemetry.addLine("Keep still, then press A on gamepad 1 for the 3-second run.");
            telemetry.addData("Current yaw", "%+.1f deg", readYaw(imu));
            telemetry.update();
            sleep(30);
        }
        return false;
    }

    private void showProbeFailure() throws InterruptedException {
        stopMotors();
        while (opModeIsActive()) {
            telemetry.addLine("FORWARD TEST - IMU HEADING HOLD V2");
            telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
            telemetry.addLine("STEERING CHECK FAILED - FORWARD RUN CANCELLED");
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

            // Fade steering with the ramp and keep both sides moving forward.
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
                              double yaw, double maxYaw, double leftPower,
                              double rightPower, double turnPower, double maxTurn,
                              double seconds, boolean finished) {
        telemetry.addLine("FORWARD TEST - IMU HEADING HOLD V2");
        telemetry.addLine("CORRECTED WHEEL MAP: encoder labels are physical positions.");
        double total = 0;
        for (int i = 0; i < position.length; i++) {
            long delta = (long) position[i] - start[i];
            telemetry.addData(NAMES[i] + " DELTA", "%+d", delta);
            total += delta;
        }
        telemetry.addData("AVERAGE ticks", "%.2f", total / position.length);
        telemetry.addData("Final/current yaw change", "%+.1f deg", yaw);
        telemetry.addData("Maximum yaw change", "%.1f deg", maxYaw);
        telemetry.addData("Status", status);
        telemetry.addData("Powered run time", "%.2f s", seconds);
        telemetry.addData("Left / right power", "%.3f / %.3f", leftPower, rightPower);
        telemetry.addData("Turn correction", "%+.3f", turnPower);
        telemetry.addData("Maximum correction", "%.3f", maxTurn);
        showProbeReadings();
        if (finished) {
            if (status.startsWith("ABORTED")) {
                telemetry.addLine("Run ended early. Check IMU orientation and steering direction.");
            } else if (maxYaw > REVIEW_YAW_DEGREES) {
                telemetry.addLine("Heading still drifted. Send results before finalizing scale.");
            } else {
                telemetry.addLine("Measure actual distance from the same frame point.");
            }
            telemetry.addLine("Record distance, all deltas, average, and yaw change.");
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
