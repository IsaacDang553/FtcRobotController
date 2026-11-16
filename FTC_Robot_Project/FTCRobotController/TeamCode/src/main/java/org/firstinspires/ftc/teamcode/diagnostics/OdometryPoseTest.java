package org.firstinspires.ftc.teamcode.diagnostics;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.TwoPodLocalizer;

/** Checks the same pod pose estimate used by Road Runner. Motors stay idle. */
@Disabled
@TeleOp(name = "Robot - Odometry Pose Test", group = "Testing")
public final class OdometryPoseTest extends LinearOpMode {
    private static final Pose2d ORIGIN = new Pose2d(0, 0, 0);

    @Override
    public void runOpMode() throws InterruptedException {
        IMU imu = hardwareMap.tryGet(IMU.class, "imu");
        if (imu == null || !imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                MecanumDrive.PARAMS.logoFacingDirection, MecanumDrive.PARAMS.usbFacingDirection)))) {
            telemetry.addLine("Could not initialize imu. Check the Control Hub IMU in the active configuration.");
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.setMsTransmissionInterval(100);
        try {
            TwoPodLocalizer localizer = new TwoPodLocalizer(hardwareMap, imu, ORIGIN);
            telemetry.addLine("Start while still. Move the robot by hand.");
            telemetry.addLine("Measure from the chassis center. A zeros the pose.");
            telemetry.update();
            waitForStart();

            Pose2d previousPose = ORIGIN;
            double totalTurn = 0;
            double peakDistance = 0;
            boolean previousA = gamepad1.a;
            while (opModeIsActive()) {
                localizer.update();
                if (gamepad1.a && !previousA) {
                    localizer.setPose(ORIGIN);
                    totalTurn = 0;
                    peakDistance = 0;
                } else {
                    totalTurn += localizer.getPose().heading.minus(previousPose.heading);
                }
                previousA = gamepad1.a;
                previousPose = localizer.getPose();
                peakDistance = Math.max(peakDistance,
                        Math.hypot(previousPose.position.x, previousPose.position.y));

                telemetry.addData("X forward (in)", "%+.2f", previousPose.position.x);
                telemetry.addData("Y left (in)", "%+.2f", previousPose.position.y);
                telemetry.addData("Turn since zero (deg)", "%+.1f", Math.toDegrees(totalTurn));
                telemetry.addData("Peak distance from zero (in)", "%.2f", peakDistance);
                telemetry.addLine("A zeros the pose while the robot is still.");
                telemetry.update();
                sleep(20);
            }
        } catch (IllegalStateException e) {
            while (!isStopRequested()) {
                telemetry.addLine(e.getMessage());
                telemetry.addLine("Press STOP and restart the test after checking the hardware.");
                telemetry.update();
                sleep(100);
            }
        }
    }
}
