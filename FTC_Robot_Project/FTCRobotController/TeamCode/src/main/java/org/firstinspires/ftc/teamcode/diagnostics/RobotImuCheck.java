package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * FTC SDK only. Maps the IMU named "imu"; does not map or power any motors.
 * Place in TeamCode/src/main/java/org/firstinspires/ftc/teamcode/diagnostics/.
 * Select TeleOp -> Robot - IMU Check. Road Runner and pods are not required.
 *
 * The open forks define FRONT. Based on the supplied photo and description,
 * the Control Hub's labeled face points RIGHT and its USB edge points DOWN.
 *
 * Keep the robot level and still for INIT/START. START zeros heading. Rotate
 * the robot by hand: left 90 degrees should give about +90 degrees, right 90
 * degrees about -90 degrees. Heading accumulates beyond the yaw wrap at 180.
 * When level, pitch and roll should both be near zero. A zeros heading again.
 * If these checks fail, resolve Hub orientation before testing motor motion.
 */
@Disabled
@TeleOp(name = "Robot - IMU Check", group = "Team")
public class RobotImuCheck extends LinearOpMode {
    private static final RevHubOrientationOnRobot.LogoFacingDirection LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.DOWN;

    @Override
    public void runOpMode() throws InterruptedException {
        IMU imu = hardwareMap.get(IMU.class, "imu");
        boolean initialized = imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(LOGO_DIRECTION, USB_DIRECTION)));
        if (!initialized) {
            telemetry.addLine("IMU initialization failed. Check the active robot configuration.");
            telemetry.update();
            return;
        }
        telemetry.setMsTransmissionInterval(100);

        while (opModeInInit()) {
            telemetry.addLine("IMU CHECK: no motors are commanded.");
            telemetry.addLine("Front = open forks. Keep the robot level and still; then START.");
            telemetry.addData("Hub mounting", "Logo %s / USB %s", LOGO_DIRECTION, USB_DIRECTION);
            showAngles(imu.getRobotYawPitchRollAngles());
            telemetry.update();
            sleep(30);
        }
        waitForStart();
        if (isStopRequested()) return;

        imu.resetYaw();
        double previousYaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
        double heading = 0;
        boolean previousA = gamepad1.a;

        while (opModeIsActive()) {
            boolean reset = gamepad1.a && !previousA;
            previousA = gamepad1.a;
            if (reset) imu.resetYaw();
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            double yaw = angles.getYaw(AngleUnit.DEGREES);
            if (reset) heading = 0;
            else heading += Math.toDegrees(Math.atan2(
                    Math.sin(Math.toRadians(yaw - previousYaw)),
                    Math.cos(Math.toRadians(yaw - previousYaw))));
            previousYaw = yaw;

            telemetry.addLine("Rotate by hand: LEFT increases heading; RIGHT decreases it.");
            telemetry.addLine("Press A while stationary to zero heading.");
            telemetry.addData("Heading since zero (deg)", "%.1f", heading);
            showAngles(angles);
            telemetry.update();
            sleep(30);
        }
    }

    private void showAngles(YawPitchRollAngles angles) {
        telemetry.addData("Yaw (deg)", "%.1f", angles.getYaw(AngleUnit.DEGREES));
        telemetry.addData("Pitch (deg)", "%.1f", angles.getPitch(AngleUnit.DEGREES));
        telemetry.addData("Roll (deg)", "%.1f", angles.getRoll(AngleUnit.DEGREES));
    }
}
