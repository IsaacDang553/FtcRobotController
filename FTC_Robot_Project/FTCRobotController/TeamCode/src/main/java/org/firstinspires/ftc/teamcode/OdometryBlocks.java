package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/** Runs the team's two-pod drive from an FTC Blocks OpMode. */
public final class OdometryBlocks extends BlocksOpModeCompanion {
    private static final double DEFAULT_STRAFE_INCHES = 24.0;

    private OdometryBlocks() {
    }

    @ExportToBlocks(
            comment = "Drive toward the fork end. Enter a distance in inches and a max motor power from 0 to 1.",
            tooltip = "Drive straight forward while holding the starting heading.",
            parameterLabels = {"Distance (inches)", "Max motor power"}
    )
    public static boolean driveForward(double inches, double maxMotorPower) {
        return moveInches(inches, maxMotorPower, 0);
    }

    @ExportToBlocks(
            comment = "Drive toward the launcher end. Enter a distance in inches and a max motor power from 0 to 1.",
            tooltip = "Drive straight backward while holding the starting heading.",
            parameterLabels = {"Distance (inches)", "Max motor power"}
    )
    public static boolean driveBackward(double inches, double maxMotorPower) {
        return moveInches(inches, maxMotorPower, 180);
    }

    @ExportToBlocks(
            comment = "Strafe 24 inches at an angle from the fork end. 90 = left, -90 = right, "
                    + "45 = forward left, -45 = forward right. The robot holds its starting heading.",
            tooltip = "Strafe 24 inches using an angle and a motor-power limit.",
            parameterLabels = {"Direction (degrees)", "Max motor power"}
    )
    public static boolean strafe(double directionDegrees, double maxMotorPower) {
        return strafeInches(directionDegrees, maxMotorPower, DEFAULT_STRAFE_INCHES);
    }

    @ExportToBlocks(
            comment = "Strafe a chosen distance in inches at an angle from the fork end. "
                    + "90 = left, -90 = right, 45 = forward left, -45 = forward right. "
                    + "The robot holds its starting heading.",
            tooltip = "Strafe using an angle, a motor-power limit and a distance.",
            parameterLabels = {"Direction (degrees)", "Max motor power", "Distance (inches)"}
    )
    public static boolean strafeInches(double directionDegrees, double maxMotorPower, double inches) {
        return moveInches(inches, maxMotorPower, directionDegrees);
    }

    @ExportToBlocks(
            comment = "Move relative to the robot's heading at the start of this block. "
                    + "The fork is the front. 0 = forward, 90 = left, -90 = right, 180 = backward. "
                    + "Max motor power is from 0 to 1. Returns true when the measured pose is within tolerance.",
            tooltip = "Move a distance in inches while holding the starting heading.",
            parameterLabels = {"Distance (inches)", "Max motor power", "Direction (degrees)"}
    )
    public static boolean moveInches(double inches, double maxMotorPower, double directionDegrees) {
        if (!Double.isFinite(inches) || inches < 0 || !Double.isFinite(directionDegrees)
                || !validPower(maxMotorPower)) {
            return fail("Enter a nonnegative distance, a finite direction, and power from 0 to 1.");
        }

        double radians = Math.toRadians(Math.IEEEremainder(directionDegrees, 360));
        double forward = Math.cos(radians);
        double left = Math.sin(radians);
        OdometryMotion.Move move = OdometryMotion.Move.drive("Move in inches",
                inches * forward, inches * left, 0, forward, left, Math.abs(left) < 1e-6, maxMotorPower);
        return run(move, inches == 0);
    }

    @ExportToBlocks(
            comment = "Rotate relative to the robot's current heading. Positive turns left and negative turns right. "
                    + "Enter an angle from -360 to 360 and max motor power from 0 to 1. "
                    + "Returns true when the measured turn is within tolerance.",
            tooltip = "Turn left or right by a signed number of degrees.",
            parameterLabels = {"Turn (degrees)", "Max motor power"}
    )
    public static boolean turnDegrees(double degrees, double maxMotorPower) {
        if (!Double.isFinite(degrees) || Math.abs(degrees) > 360 || !validPower(maxMotorPower)) {
            return fail("Enter a turn from -360 to 360 degrees and power from 0 to 1.");
        }
        OdometryMotion.Move move = OdometryMotion.Move.turn("Turn in degrees", degrees, 0, 0, maxMotorPower);
        return run(move, degrees == 0);
    }

    private static boolean run(OdometryMotion.Move move, boolean noMotion) {
        LinearOpMode active = linearOpMode;
        if (active == null || !active.opModeIsActive()) {
            return fail("Call the odometry block after START in a Blocks OpMode.");
        }
        // A background ball-agitation command must release these same four drive motors.
        Shake.stop();
        if (noMotion) {
            return true;
        }

        try {
            // The localizer takes its first pod and IMU readings as the origin for this block.
            MecanumDrive drive = new MecanumDrive(active.hardwareMap, new Pose2d(0, 0, 0), true);
            OdometryMotion motion = new OdometryMotion(active, drive);
            OdometryMotion.Result result = motion.run(move, () -> !active.opModeIsActive(),
                    reading -> show(active, reading));
            if (active.opModeIsActive()) {
                show(active, result);
            }
            return result.complete;
        } catch (IllegalArgumentException | IllegalStateException failure) {
            return fail("Aborted - " + failure.getMessage());
        }
    }

    private static void show(LinearOpMode active, OdometryMotion.Result result) {
        active.telemetry.addData("Odometry block", result.status);
        active.telemetry.addData("Peak wheel command", "%.1f%%", 100 * result.peakWheelPower);
        if (result.move.isTurn()) {
            active.telemetry.addData("Turn (deg) target / measured", "%+.1f / %+.1f",
                    result.move.turnDegrees, result.turnDegrees);
        } else {
            active.telemetry.addData("Along / off line (in)", "%.2f / %+.2f", result.along(), result.offLine());
            active.telemetry.addData("Heading change (deg)", "%+.1f", result.turnDegrees);
        }
        active.telemetry.update();
    }

    private static boolean validPower(double power) {
        return power >= 0 && power <= 1;
    }

    private static boolean fail(String message) {
        if (linearOpMode != null && !linearOpMode.isStopRequested()) {
            linearOpMode.telemetry.addData("Odometry block", message);
            linearOpMode.telemetry.update();
        }
        return false;
    }
}
