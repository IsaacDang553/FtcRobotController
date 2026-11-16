package org.firstinspires.ftc.teamcode.tuning;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.Drawing;
import org.firstinspires.ftc.teamcode.Localizer;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.TankDrive;

import java.util.function.Consumer;

@Disabled
@TeleOp(name = "Robot - Localization Test", group = "Tuning")
public class LocalizationTest extends LinearOpMode {
    private static final PoseVelocity2d STOPPED =
            new PoseVelocity2d(new Vector2d(0, 0), 0);

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());
        Pose2d origin = new Pose2d(0, 0, 0);

        if (TuningOpModes.DRIVE_CLASS.equals(MecanumDrive.class)) {
            MecanumDrive drive = new MecanumDrive(hardwareMap, origin, true);
            runTest(drive.localizer, drive::updatePoseEstimate, drive::setDrivePowers, true);
        } else if (TuningOpModes.DRIVE_CLASS.equals(TankDrive.class)) {
            TankDrive drive = new TankDrive(hardwareMap, origin);
            runTest(drive.localizer, drive::updatePoseEstimate, drive::setDrivePowers, false);
        } else {
            throw new IllegalStateException("Unsupported drive class for the localization test.");
        }
    }

    private void runTest(Localizer localizer, Runnable updatePose,
                         Consumer<PoseVelocity2d> setDrivePowers, boolean canStrafe)
            throws InterruptedException {
        IllegalStateException localizationFailure = null;
        try {
            waitForStart();
            while (opModeIsActive()) {
                try {
                    updatePose.run();
                } catch (IllegalStateException e) {
                    // A hub read can be interrupted by STOP. Check the OpMode state after cleanup.
                    localizationFailure = e;
                    break;
                }
                if (isStopRequested() || Thread.currentThread().isInterrupted()) {
                    break;
                }

                double strafe = canStrafe ? -gamepad1.left_stick_x : 0.0;
                setDrivePowers.accept(new PoseVelocity2d(
                        new Vector2d(-gamepad1.left_stick_y, strafe), -gamepad1.right_stick_x));

                Pose2d pose = localizer.getPose();
                telemetry.addData("x", pose.position.x);
                telemetry.addData("y", pose.position.y);
                telemetry.addData("heading (deg)", Math.toDegrees(pose.heading.toDouble()));
                telemetry.update();

                TelemetryPacket packet = new TelemetryPacket();
                packet.fieldOverlay().setStroke("#3F51B5");
                Drawing.drawRobot(packet.fieldOverlay(), pose);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
            }
        } finally {
            setDrivePowers.accept(STOPPED);
        }

        if (localizationFailure != null) {
            while (opModeIsActive()) {
                telemetry.addData("Localization stopped", localizationFailure.getMessage());
                telemetry.addLine("Press STOP to exit the test.");
                telemetry.update();
                sleep(100);
            }
        }
    }
}
