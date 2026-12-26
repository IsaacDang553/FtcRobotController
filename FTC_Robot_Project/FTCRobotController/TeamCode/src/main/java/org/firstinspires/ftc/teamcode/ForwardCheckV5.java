package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;


@Autonomous(name = "V5 - Hub yaw 12 in", group = "Diagnostics")
public final class ForwardCheckV5 extends LinearOpMode {
    @Override public void runOpMode() {
        Pose2d origin = new Pose2d(0, 0, 0);
        MecanumDrive drive = new MecanumDrive(hardwareMap, origin, true);
        if (!(drive.localizer instanceof PinpointLocalizer)) {
            telemetry.addLine("Pinpoint disabled. Test canceled.");
            telemetry.update();
            waitForStart();
            return;
        }
        PinpointLocalizer pods = (PinpointLocalizer) drive.localizer;
        String directions = "X " + pods.initialParDirection + " / Y " + pods.initialPerpDirection;
        pods.useHubYaw(drive.lazyImu.get(), origin);
        pods.update();
        pods.setPose(origin);
        while (!isStarted() && !isStopRequested()) {
            pods.update();
            Pose2d pose = pods.getPose();
            telemetry.addData("V5 pods", directions);
            telemetry.addData("X / Y inches", "%+.2f / %+.2f", pose.position.x, pose.position.y);
            telemetry.addData("Hub turn (deg)", "%+.1f", Math.toDegrees(pose.heading.log()));
            telemetry.addLine("Forward +X, left +Y, left turn positive. A zeros.");
            if (gamepad1.a) pods.setPose(origin);
            telemetry.addLine("START drives 12 inches at up to 40%.");
            telemetry.update();
            sleep(50);
        }
        if (!opModeIsActive()) return;

        pods.update();
        pods.setPose(origin);
        OdometryMotion motion = new OdometryMotion(this, drive, true);
        OdometryMotion.Move forward = OdometryMotion.Move.drive("Forward", 12, 0, 0, 1, 0, true, 0.40);
        OdometryMotion.Result result = motion.run(forward, () -> !opModeIsActive(), reading -> {});
        if (!opModeIsActive()) return;
        while (opModeIsActive()) {
            telemetry.addData("V5 Hub yaw", result.status);
            telemetry.addData("Pods", directions);
            telemetry.addData("Along / off (in)", "%+.2f / %+.2f", result.along(), result.offLine());
            telemetry.addData("Hub at exit (deg)", "%+.1f", result.turnDegrees);
            telemetry.addData("Peak wheel", "%.1f%%", 100 * result.peakWheelPower);
            telemetry.update();
            sleep(100);
        }
    }
}
