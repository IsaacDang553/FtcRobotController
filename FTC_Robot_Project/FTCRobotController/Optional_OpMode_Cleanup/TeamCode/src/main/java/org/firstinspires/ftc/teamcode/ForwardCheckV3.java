package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import java.util.Locale;

@com.qualcomm.robotcore.eventloop.opmode.Disabled // Superseded diagnostic; remove this annotation to restore.

@Autonomous(name = "V3 - Forward 12 in", group = "Diagnostics")
public final class ForwardCheckV3 extends LinearOpMode {
    private static double yaw(MecanumDrive drive) {
        try {
            return drive.lazyImu.get().getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        } catch (RuntimeException unavailable) {
            return Double.NaN;
        }
    }

    private static String delta(double start, double end) {
        double degrees = Math.IEEEremainder(end - start, 360);
        return Double.isFinite(degrees) ? String.format(Locale.US, "%+.1f", degrees) : "unavailable";
    }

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
        double initialYaw = yaw(drive);
        pods.update();
        pods.setPose(origin);
        while (!isStarted() && !isStopRequested()) {
            pods.update();
            Pose2d pose = pods.getPose();
            telemetry.addData("V3 pods", directions);
            telemetry.addData("X / Y inches", "%+.2f / %+.2f", pose.position.x, pose.position.y);
            telemetry.addData("Pinpoint / Hub deg", "%+.1f / %s",
                    Math.toDegrees(pose.heading.log()), delta(initialYaw, yaw(drive)));
            telemetry.addLine("Push forward for +X. Return to start and clear the path.");
            telemetry.addLine("START drives 12 inches at up to 40%.");
            telemetry.update();
            sleep(50);
        }
        if (!opModeIsActive()) return;

        double startYaw = yaw(drive);
        pods.update();
        pods.setPose(origin);
        OdometryMotion motion = new OdometryMotion(this, drive, true);
        OdometryMotion.Move forward = OdometryMotion.Move.drive("Forward", 12, 0, 0, 1, 0, true, 0.40);
        OdometryMotion.Result result = motion.run(forward, () -> !opModeIsActive(), reading -> {});
        if (!opModeIsActive()) return;
        sleep(400);
        if (!opModeIsActive()) return;
        String hub = delta(startYaw, yaw(drive));
        String pinpoint;
        try {
            pods.update();
            pinpoint = delta(0, Math.toDegrees(pods.getPose().heading.log()));
        } catch (IllegalStateException fault) {
            pinpoint = fault.getMessage();
        }
        while (opModeIsActive()) {
            telemetry.addData("V3", result.status);
            telemetry.addData("Pods", directions);
            telemetry.addData("Along / off (in)", "%+.2f / %+.2f", result.along(), result.offLine());
            telemetry.addData("Pinpoint at exit (deg)", "%+.1f", result.turnDegrees);
            telemetry.addData("Settled Pinpoint / Hub (deg)", "%s / %s", pinpoint, hub);
            telemetry.addData("Peak wheel", "%.1f%%", 100 * result.peakWheelPower);
            telemetry.update();
            sleep(100);
        }
    }
}
