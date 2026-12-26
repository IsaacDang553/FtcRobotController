package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import java.util.function.Function;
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

        return run(start -> {
            double direction = Math.toRadians(Math.IEEEremainder(directionDegrees, 360));
            double radians = start.heading.toDouble() + direction;
            double x = Math.cos(radians), y = Math.sin(radians);
            return OdometryMotion.Move.drive("Move in inches",
                    start.position.x + inches * x, start.position.y + inches * y,
                    Math.toDegrees(start.heading.toDouble()), x, y,
                    Math.abs(Math.sin(direction)) < 1e-6, maxMotorPower);
        }, inches == 0, false);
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
        return run(start -> OdometryMotion.Move.turn("Turn in degrees", degrees,
                start.position.x, start.position.y, maxMotorPower), degrees == 0, false);
    }

    @ExportToBlocks(tooltip = "Set the starting field pose after START. Repeating the same origin preserves the current pose. 0 degrees faces +X, 90 faces +Y.",
            parameterLabels = {"X (inches)", "Y (inches)", "Heading (degrees)"})
    public static boolean initializeOdometry(double x, double y, double headingDegrees) {
        try {
            FieldOdometry.initialize(linearOpMode, FieldOdometry.pose(x, y, headingDegrees));
            return true;
        } catch (RuntimeException failure) { return fail(failure.getMessage()); }
    }

    @ExportToBlocks(tooltip = "Set or reassign a KNOWN field pose while stationary. Does not move the robot. Do not call in a loop.",
            parameterLabels = {"X (inches)", "Y (inches)", "Heading (degrees)"})
    public static boolean resetPose(double x, double y, double headingDegrees) {
        try {
            FieldOdometry.reset(linearOpMode, FieldOdometry.pose(x, y, headingDegrees));
            return true;
        } catch (RuntimeException failure) { return fail(failure.getMessage()); }
    }

    @ExportToBlocks(tooltip = "Drive to a field coordinate while holding the current heading. Initialize first.",
            parameterLabels = {"X (inches)", "Y (inches)", "Max motor power"})
    public static boolean driveTo(double x, double y, double maxMotorPower) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !validPower(maxMotorPower))
            return fail("Enter finite coordinates and power from 0 to 1.");
        return run(start -> {
            double dx = x - start.position.x, dy = y - start.position.y;
            double distance = Math.hypot(dx, dy);
            if (distance <= 0.05) return null;
            double heading = start.heading.toDouble();
            double left = -dx * Math.sin(heading) + dy * Math.cos(heading);
            return OdometryMotion.Move.drive("Drive to field coordinate", x, y,
                    Math.toDegrees(heading), dx, dy, Math.abs(left / distance) < 1e-6, maxMotorPower);
        }, false, true);
    }

    @ExportToBlocks(tooltip = "Turn by the shortest signed angle to an absolute field heading. Initialize first.",
            parameterLabels = {"Heading (degrees)", "Max motor power"})
    public static boolean turnTo(double headingDegrees, double maxMotorPower) {
        if (!Double.isFinite(headingDegrees) || !validPower(maxMotorPower))
            return fail("Enter a finite heading and power from 0 to 1.");
        return run(start -> {
            double delta = Math.IEEEremainder(Math.IEEEremainder(headingDegrees, 360)
                    - Math.toDegrees(start.heading.toDouble()), 360);
            if (Math.abs(delta) <= 0.3) return null;
            return OdometryMotion.Move.turn("Turn to field heading", delta,
                    start.position.x, start.position.y, maxMotorPower);
        }, false, true);
    }

    @ExportToBlocks(tooltip = "Drive to X/Y then turn to heading. Stops if a stage fails. Initialize first.",
            parameterLabels = {"X (inches)", "Y (inches)", "Heading (degrees)", "Max motor power"})
    public static boolean moveToPose(double x, double y, double headingDegrees, double maxMotorPower) {
        if (!Double.isFinite(headingDegrees)) return fail("Enter a finite heading.");
        if (!driveTo(x, y, maxMotorPower) || !turnTo(headingDegrees, maxMotorPower)) return false;
        try {
            Pose2d pose = FieldOdometry.sample(linearOpMode);
            double angleError = Math.IEEEremainder(Math.IEEEremainder(headingDegrees, 360)
                    - Math.toDegrees(pose.heading.toDouble()), 360);
            // The turn can shift the chassis. Never claim pose success without checking it.
            if (Math.hypot(x - pose.position.x, y - pose.position.y) > 1.5
                    || Math.abs(angleError) > 0.3)
                return fail("Stopped - final pose outside tolerance.");
            return true;
        } catch (RuntimeException failure) { return fail(failure.getMessage()); }
    }

    @ExportToBlocks(tooltip = "Refresh field odometry. Returns false if no valid field pose is available.")
    public static boolean updateOdometry() {
        try { FieldOdometry.sample(linearOpMode); return true; }
        catch (RuntimeException failure) { return fail(failure.getMessage()); }
    }

    @ExportToBlocks(tooltip = "Read estimated field X in inches. NaN if unavailable.")
    public static double getX() { return readPose(p -> p.position.x); }

    @ExportToBlocks(tooltip = "Read estimated field Y in inches. NaN if unavailable.")
    public static double getY() { return readPose(p -> p.position.y); }

    @ExportToBlocks(tooltip = "Read estimated field heading in degrees, wrapped around +/-180. NaN if unavailable.")
    public static double getHeading() { return readPose(p -> Math.toDegrees(p.heading.toDouble())); }

    private static double readPose(Function<Pose2d, Double> getter) {
        try { return getter.apply(FieldOdometry.sample(linearOpMode)); }
        catch (RuntimeException failure) { fail(failure.getMessage()); return Double.NaN; }
    }

    private static boolean run(Function<Pose2d, OdometryMotion.Move> plan, boolean noMotion, boolean absolute) {
        LinearOpMode active = linearOpMode;
        if (active == null || !active.opModeIsActive()) {
            return fail("Call the odometry block after START in a Blocks OpMode.");
        }
        try {
            Shake.stop();
            boolean field = FieldOdometry.isInitialized(active);
            if (absolute && !field) return fail("Call initializeOdometry first.");
            if (noMotion && !field) return true;
            MecanumDrive drive = FieldOdometry.forRelative(active);
            Pose2d start = field ? FieldOdometry.sample(active) : drive.localizer.getPose();
            if (noMotion) return true;
            OdometryMotion.Move move = plan.apply(start);
            if (move == null) return true;
            OdometryMotion motion = new OdometryMotion(active, drive, true);
            OdometryMotion.Result result = motion.run(move, () -> !active.opModeIsActive(),
                    reading -> show(active, reading));
            if (active.opModeIsActive()) show(active, result);
            // A failed or canceled move is not safe to chain without a known pose recovery.
            if (field && !result.complete) FieldOdometry.invalidate(active);
            return result.complete;
        } catch (RuntimeException failure) {
            FieldOdometry.invalidate(active);
            return fail("Aborted - " + failure.getMessage());
        }
    }

    private static void show(LinearOpMode active, OdometryMotion.Result result) {
        active.telemetry.addData("V7 Hub yaw", result.status);
        active.telemetry.addData("Pose X / Y / heading", "%.2f / %.2f / %.1f",
                result.pose.position.x, result.pose.position.y, Math.toDegrees(result.pose.heading.toDouble()));
        active.telemetry.addData("Peak wheel command", "%.1f%%", 100 * result.peakWheelPower);
        if (result.adaptiveTranslation) {
            active.telemetry.addData("Approach voltage / speed", "%.2f V / %.2f in/s",
                    result.approachVoltage, result.approachSpeed);
            active.telemetry.addData("Approach request / applied", "%.1f%% / %.1f%%",
                    100 * result.approachRequested, 100 * result.approachApplied);
            active.telemetry.addData("Approach boost / peak", "%.1f%% / %.1f%%",
                    100 * result.approachBoost, 100 * result.peakApproachBoost);
            active.telemetry.addData("Approach brake margin", "%.2f in", result.approachBrakeMargin);
        }
        if (result.calibratedBraking) active.telemetry.addData("V7 speed / brake cutoff", "%.2f / %.2f %s",
                result.calibratedSpeed, result.calibratedCutoff, result.move.isTurn()?"deg/s, deg":"in/s, in");
        if (result.move.isTurn()) {
            active.telemetry.addData("Turn (deg) target / measured", "%+.1f / %+.1f",
                    result.move.turnDegrees, result.turnDegrees);
        } else {
            active.telemetry.addData("Along / off line (in)", "%.2f / %+.2f", result.along(), result.offLine());
            active.telemetry.addData("Hub turn (deg)", "%+.1f", result.turnDegrees);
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
