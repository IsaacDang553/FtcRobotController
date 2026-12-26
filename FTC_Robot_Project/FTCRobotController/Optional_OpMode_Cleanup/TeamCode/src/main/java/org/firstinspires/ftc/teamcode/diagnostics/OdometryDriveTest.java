package org.firstinspires.ftc.teamcode.diagnostics;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.OdometryMotion;
import org.firstinspires.ftc.teamcode.OdometryMotion.Result;

/** Button-controlled turn, strafe, and diagonal tests using the pods and IMU. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled // Superseded diagnostic; remove this annotation to restore.
@TeleOp(name = "Robot - Odometry Drive Test", group = "Testing")
public final class OdometryDriveTest extends LinearOpMode {
    private static final int A = 1;
    private static final int B = 2;
    private static final int X = 4;
    private static final int Y = 8;
    private static final int DPAD_LEFT = 16;
    private static final int DPAD_RIGHT = 32;

    private static final double DISTANCE_INCHES = 24.0;
    private static final double DIAGONAL = Math.sqrt(0.5);
    private static final Pose2d ORIGIN = new Pose2d(0, 0, 0);

    private enum Move {
        LEFT_90("Left 90 deg", 0, 0, 90),
        RIGHT_90("Right 90 deg", 0, 0, -90),
        LEFT_360("Left 360 deg", 0, 0, 360),
        RIGHT_360("Right 360 deg", 0, 0, -360),
        STRAFE_LEFT("Left 24 in", 0, 1, 0),
        STRAFE_RIGHT("Right 24 in", 0, -1, 0),
        FORWARD_LEFT("Forward-left 24 in", DIAGONAL, DIAGONAL, 0),
        FORWARD_RIGHT("Forward-right 24 in", DIAGONAL, -DIAGONAL, 0),
        BACK_LEFT("Back-left 24 in", -DIAGONAL, DIAGONAL, 0),
        BACK_RIGHT("Back-right 24 in", -DIAGONAL, -DIAGONAL, 0);

        final String label;
        final double forward;
        final double left;
        final double turnDegrees;

        Move(String label, double forward, double left, double turnDegrees) {
            this.label = label;
            this.forward = forward;
            this.left = left;
            this.turnDegrees = turnDegrees;
        }

        OdometryMotion.Move command() {
            if (turnDegrees != 0) {
                return OdometryMotion.Move.turn(label, turnDegrees, 0, 0);
            }
            return OdometryMotion.Move.drive(label, forward * DISTANCE_INCHES,
                    left * DISTANCE_INCHES, 0, forward, left, false);
        }
    }

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, ORIGIN, true);
        OdometryMotion motion = new OdometryMotion(this, drive);
        telemetry.setMsTransmissionInterval(100);

        boolean strafeMode = false;
        Result result = null;
        String readFailure = null;
        show(strafeMode, result, null);
        waitForStart();
        int previousButtons = readButtons();

        while (opModeIsActive()) {
            boolean selectTurn = gamepad1.left_bumper;
            boolean selectStrafe = gamepad1.right_bumper;
            if (selectTurn != selectStrafe && strafeMode != selectStrafe) {
                strafeMode = selectStrafe;
                result = null;
                readFailure = null;
            }

            int buttons = readButtons();
            // Require a release between tests, including after leaving INIT.
            if (previousButtons == 0 && !selectTurn && !selectStrafe
                    && !gamepad1.back && !gamepad1.start) {
                Move move = selectMove(strafeMode, buttons);
                if (move != null) {
                    boolean currentMode = strafeMode;
                    result = null;
                    readFailure = null;
                    // Begin each button test at zero after taking a fresh sensor sample.
                    try {
                        drive.updatePoseEstimate();
                        drive.localizer.setPose(ORIGIN);
                        result = motion.run(move.command(), () -> gamepad1.back,
                                reading -> show(currentMode, reading, null));
                    } catch (IllegalStateException failure) {
                        if (isStopRequested()) return;
                        readFailure = failure.getMessage();
                    }
                    buttons = readButtons();
                }
            }
            previousButtons = buttons;
            if (isStopRequested()) {
                return;
            }
            show(strafeMode, result, readFailure);
            sleep(20);
        }
    }

    private int readButtons() {
        return (gamepad1.a ? A : 0) | (gamepad1.b ? B : 0)
                | (gamepad1.x ? X : 0) | (gamepad1.y ? Y : 0)
                | (gamepad1.dpad_left ? DPAD_LEFT : 0) | (gamepad1.dpad_right ? DPAD_RIGHT : 0);
    }

    private static Move selectMove(boolean strafeMode, int buttons) {
        switch (buttons) {
            case A: return strafeMode ? Move.FORWARD_LEFT : Move.LEFT_90;
            case B: return strafeMode ? Move.FORWARD_RIGHT : Move.RIGHT_90;
            case X: return strafeMode ? Move.BACK_LEFT : Move.LEFT_360;
            case Y: return strafeMode ? Move.BACK_RIGHT : Move.RIGHT_360;
            case DPAD_LEFT: return strafeMode ? Move.STRAFE_LEFT : null;
            case DPAD_RIGHT: return strafeMode ? Move.STRAFE_RIGHT : null;
            default: return null;
        }
    }

    private void show(boolean strafeMode, Result run, String readFailure) {
        telemetry.addLine("LB Turn | RB Strafe | BACK cancel");
        telemetry.addData("Mode", strafeMode ? "Strafe" : "Turn");
        if (readFailure != null) {
            telemetry.addData("Status", "Aborted - " + readFailure);
        }
        if (run == null) {
            if (strafeMode) {
                telemetry.addLine("D-pad LEFT/RIGHT: 24 in sideways");
                telemetry.addLine("A/B: forward-left / forward-right");
                telemetry.addLine("X/Y: back-left / back-right");
            } else {
                telemetry.addLine("A/B: left/right 90 deg");
                telemetry.addLine("X/Y: left/right 360 deg");
            }
        } else {
            telemetry.addData("Test", run.move.label);
            telemetry.addData("Status", run.status);
            telemetry.addData("X / Y (in)", "%+.2f / %+.2f", run.pose.position.x, run.pose.position.y);
            telemetry.addData("Turn (deg)", "%+.1f", run.turnDegrees);
            if (run.move.isTurn()) {
                telemetry.addData("Peak center travel (in)", "%.2f", run.peakCenterTravel);
            } else {
                telemetry.addData("Along / off line (in)", "%+.2f / %+.2f", run.along(), run.offLine());
            }
        }
        telemetry.update();
    }
}
