package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.ColorSensor;

@Disabled // Older color readout; use BallColorCalibration when sensor work begins.
@TeleOp(name = "Color Sensor Test", group = "Testing")
public class ColorSensorTest extends LinearOpMode {

    @Override
    public void runOpMode() throws InterruptedException {

        // Must match the device name in your robot configuration.
        ColorSensor colorSensor =
                hardwareMap.get(ColorSensor.class, "colorSensor");

        telemetry.addLine("Color sensor ready.");
        telemetry.addLine("Press START, then hold a colored object nearby.");
        telemetry.update();

        waitForStart();

        while (opModeIsActive()) {
            int red = colorSensor.red();
            int green = colorSensor.green();
            int blue = colorSensor.blue();
            int alpha = colorSensor.alpha();

            telemetry.addData("Red", red);
            telemetry.addData("Green", green);
            telemetry.addData("Blue", blue);
            telemetry.addData("Alpha / clear", alpha);
            telemetry.update();

            sleep(100);
        }
    }
}