package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.acmerobotics.roadrunner.Pose2d;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;

/** Describe the steps first, then run them together from a Blocks OpMode. */
public final class OdometrySequenceBlocks extends BlocksOpModeCompanion {
    private OdometrySequenceBlocks() {
    }

    @ExportToBlocks(
            tooltip = "Add a forward move to the sequence text.",
            parameterLabels = {"Distance (inches)", "Max motor power"}
    )
    public static String forwardStep(double inches, double maxMotorPower) {
        return moveStep(inches, 0, maxMotorPower);
    }

    @ExportToBlocks(
            tooltip = "Add a backward move to the sequence text.",
            parameterLabels = {"Distance (inches)", "Max motor power"}
    )
    public static String backwardStep(double inches, double maxMotorPower) {
        return moveStep(inches, 180, maxMotorPower);
    }

    @ExportToBlocks(
            comment = "Positive angles turn left. A turn up to 90 degrees can blend between two moves "
                    + "in the same field direction, each at least 8 inches long.",
            tooltip = "Add a turn to the sequence text.",
            parameterLabels = {"Turn (degrees)", "Max motor power"}
    )
    public static String turnStep(double degrees, double maxMotorPower) {
        return "T," + degrees + "," + maxMotorPower + ";";
    }

    @ExportToBlocks(
            comment = "Use the heading planned at this step. 0 is forward, 90 left, 180 backward, 270 right.",
            tooltip = "Add a move at the specified travel angle to the sequence text.",
            parameterLabels = {"Direction (degrees)", "Max motor power", "Distance (inches)"}
    )
    public static String strafeStep(double directionDegrees, double maxMotorPower, double inches) {
        return moveStep(inches, directionDegrees, maxMotorPower);
    }

    @ExportToBlocks(
            comment = "Use the Text join block to combine the step blocks in order, with no text between them. "
                    + "Call runSequence after START. Compatible moves blend together. "
                    + "Separate travel directions are completed as individual moves.",
            tooltip = "Run a joined sequence and return whether it finished within tolerance.",
            parameterLabels = {"Joined steps"}
    )
    public static boolean runSequence(String steps) {
        return run(steps, 0);
    }

    @ExportToBlocks(
            comment = "Join the same step blocks as runSequence and choose a corner radius in inches. "
                    + "For a 90 degree corner the arc begins one radius before the waypoint. "
                    + "The radius shrinks when adjacent moves are short. Start with a 6 inch radius on 24 inch legs.",
            tooltip = "Round corners of up to 90 degrees while following the joined steps.",
            parameterLabels = {"Joined steps", "Corner radius (inches)"}
    )
    public static boolean runRoundedSequence(String steps, double radiusInches) {
        return run(steps, radiusInches);
    }

    private static boolean run(String steps, double radiusInches) {
        LinearOpMode active = linearOpMode;
        if (active == null || !active.opModeIsActive()) {
            return false;
        }
        try {
            Shake.stop();
            boolean field = FieldOdometry.isInitialized(active);
            MecanumDrive drive = FieldOdometry.forRelative(active);
            Pose2d start = field ? FieldOdometry.sample(active) : drive.localizer.getPose();
            boolean complete = OdometrySequence.parse(steps, start).run(active, radiusInches, drive);
            if (!complete && field) FieldOdometry.invalidate(active);
            return complete;
        } catch (RuntimeException failure) {
            FieldOdometry.invalidate(active);
            if (active.opModeIsActive()) {
                active.telemetry.addData("Sequence", "Aborted - " + failure.getMessage());
                active.telemetry.update();
            }
            return false;
        }
    }

    private static String moveStep(double inches, double directionDegrees, double maxMotorPower) {
        return "M," + inches + "," + directionDegrees + "," + maxMotorPower + ";";
    }
}
