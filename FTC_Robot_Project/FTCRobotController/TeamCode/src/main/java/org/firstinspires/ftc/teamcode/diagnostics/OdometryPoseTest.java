package org.firstinspires.ftc.teamcode.diagnostics;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.PinpointLocalizer;

/** Hand-push setup: no drivetrain, intake, transfer or launcher motor commands. */
@TeleOp(name = "Robot - Pinpoint Setup", group = "Testing")
@SuppressWarnings("unused") // FTC discovers this OpMode through its TeleOp annotation.
public final class OdometryPoseTest extends LinearOpMode {
    private static final Pose2d ORIGIN = new Pose2d(0, 0, 0);

    @Override public void runOpMode() throws InterruptedException {
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Keep the robot STILL during INIT / calibration.");
        telemetry.update();
        try {
            if (!MecanumDrive.PARAMS.usePinpoint)
                throw new IllegalStateException("Set MecanumDrive.PARAMS.usePinpoint = true for this setup test");
            PinpointLocalizer localizer = (PinpointLocalizer)
                    MecanumDrive.createTrackingLocalizer(hardwareMap, ORIGIN);
            localizer.resetAndCalibrate(ORIGIN);
            Pose2d previousPose = ORIGIN;
            double totalTurn = 0, peakDistance = 0;
            boolean prevA=gamepad1.a, prevB=gamepad1.b, prevX=gamepad1.x, prevY=gamepad1.y;
            // Preview works during INIT and after START. The test only reads tracking.
            while (!isStopRequested()) {
                boolean a=gamepad1.a, b=gamepad1.b, x=gamepad1.x, y=gamepad1.y;
                boolean flipX=x&&!prevX, flipY=y&&!prevY;
                boolean recalibrate=b&&!prevB;
                if (flipX || flipY) {
                    if (flipX) PinpointLocalizer.PARAMS.reverseX=!PinpointLocalizer.PARAMS.reverseX;
                    if (flipY) PinpointLocalizer.PARAMS.reverseY=!PinpointLocalizer.PARAMS.reverseY;
                    recalibrate=true;
                }
                if (recalibrate) {
                    localizer=(PinpointLocalizer)MecanumDrive.createTrackingLocalizer(hardwareMap, ORIGIN);
                    localizer.resetAndCalibrate(ORIGIN);
                }
                localizer.update();
                if ((a&&!prevA) || recalibrate) {
                    localizer.setPose(ORIGIN); totalTurn=peakDistance=0;
                } else totalTurn+=localizer.getPose().heading.minus(previousPose.heading);
                previousPose=localizer.getPose();
                peakDistance=Math.max(peakDistance,Math.hypot(previousPose.position.x,previousPose.position.y));
                prevA=a; prevB=b; prevX=x; prevY=y;

                telemetry.addData("Pinpoint", "%s | firmware %d | four-bar pods",
                        localizer.deviceStatus(), localizer.firmwareVersion());
                telemetry.addData("X forward / Y left (in)", "%+.2f / %+.2f",
                        previousPose.position.x, previousPose.position.y);
                telemetry.addData("Turn since zero (deg)", "%+.1f", Math.toDegrees(totalTurn));
                telemetry.addData("Peak distance (in)", "%.2f", peakDistance);
                telemetry.addData("Pod directions", "X %s | Y %s", localizer.initialParDirection,
                        localizer.initialPerpDirection);
                telemetry.addData("Applied offsets (mm)", "X-pod left %.3f | Y-pod forward %.3f",
                        localizer.appliedXOffsetMm, localizer.appliedYOffsetMm);
                telemetry.addLine("Push FORWARD: +X. Push LEFT: +Y. Turn LEFT: +degrees.");
                telemetry.addLine("A zero | B calibrate | X flip forward pod | Y flip sideways pod");
                telemetry.addLine("Keep STILL for B/X/Y. Save changed directions in code before a power cycle.");
                telemetry.update();
                sleep(20);
            }
        } catch (RuntimeException failure) {
            while (!isStopRequested()) {
                telemetry.addData("Pinpoint setup", failure.getMessage());
                telemetry.addLine("Check configuration name pinpoint, I2C cable and both pods. STOP, then retry.");
                telemetry.update();
                sleep(100);
            }
        }
    }
}
