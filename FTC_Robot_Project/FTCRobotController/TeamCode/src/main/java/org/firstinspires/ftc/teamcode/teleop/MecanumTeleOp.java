package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Mecanum TeleOp", group = "Drive")
public class MecanumTeleOp extends LinearOpMode {

    // DRIVER SETTINGS
    private static final double NORMAL_SPEED = 0.70;
    private static final double SLOW_SPEED = 0.30;
    private static final double TURN_SCALE = 0.70;
    private static final double STRAFE_SCALE = 1.00;
    private static final double DEADBAND = 0.05;

    // false = direct response; true = gentler near stick center
    private static final boolean SQUARE_INPUTS = false;

    private DcMotor frontLeft;
    private DcMotor frontRight;
    private DcMotor backLeft;
    private DcMotor backRight;

    @Override
    public void runOpMode() {

        // 1. Connect Java variables to configured hardware.
        // Corrected physical wheel positions; keep the existing Hub configuration names.
        // FL=Expansion3/frontRight, BL=Expansion2/backRight,
        // FR=Control1/backLeft, BR=Control0/frontLeft.
        frontLeft = hardwareMap.get(DcMotor.class, "frontRight");
        frontRight = hardwareMap.get(DcMotor.class, "backLeft");
        backLeft = hardwareMap.get(DcMotor.class, "backRight");
        backRight = hardwareMap.get(DcMotor.class, "frontLeft");

        // 2. Starting directions.
        frontLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        backLeft.setDirection(DcMotorSimple.Direction.FORWARD);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.REVERSE);

        // 3. Prepare all four motors.
        DcMotor[] driveMotors = {
                frontLeft, frontRight, backLeft, backRight
        };

        for (DcMotor motor : driveMotors) {
            motor.setPower(0);
            motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }

        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Ready: Mecanum TeleOp");
        telemetry.addLine("Left stick: move. Right stick: turn.");
        telemetry.addLine("Hold right bumper for slow mode.");
        telemetry.update();

        waitForStart();

        try {
            while (opModeIsActive()) {

                // 4. Read and shape driver inputs.
                // Pushing a joystick forward gives negative Y,
                // so negate Y to make forward positive.
                double forward = shapeInput(-gamepad1.left_stick_y);
                double strafe = shapeInput(gamepad1.left_stick_x)
                        * STRAFE_SCALE;
                double turn = shapeInput(gamepad1.right_stick_x)
                        * TURN_SCALE;

                // 5. Mix movement and turning for each wheel.
                double fl = forward + strafe + turn;
                double fr = forward - strafe - turn;
                double bl = forward - strafe + turn;
                double br = forward + strafe - turn;

                // 6. Normalize together, preserving their ratios.
                double largest = Math.max(
                        Math.max(Math.abs(fl), Math.abs(fr)),
                        Math.max(Math.abs(bl), Math.abs(br))
                );

                double denominator = Math.max(1.0, largest);

                // 7. Choose overall speed.
                double speed = gamepad1.right_bumper
                        ? SLOW_SPEED
                        : NORMAL_SPEED;

                fl = fl / denominator * speed;
                fr = fr / denominator * speed;
                bl = bl / denominator * speed;
                br = br / denominator * speed;

                // 8. Apply the final motor commands.
                frontLeft.setPower(fl);
                frontRight.setPower(fr);
                backLeft.setPower(bl);
                backRight.setPower(br);

                // 9. Show what the program is commanding.
                telemetry.addData("Mode",
                        gamepad1.right_bumper ? "SLOW" : "NORMAL");
                telemetry.addData("Inputs",
                        "Forward %.2f | Strafe %.2f | Turn %.2f",
                        forward, strafe, turn);
                telemetry.addData("Front motors",
                        "Left %.2f | Right %.2f", fl, fr);
                telemetry.addData("Back motors",
                        "Left %.2f | Right %.2f", bl, br);
                telemetry.update();

                idle();
            }
        } finally {
            frontLeft.setPower(0);
            frontRight.setPower(0);
            backLeft.setPower(0);
            backRight.setPower(0);
        }
    }

    private double shapeInput(double input) {
        double magnitude = Math.abs(input);

        if (magnitude <= DEADBAND) {
            return 0.0;
        }

        // Rescale the remaining stick travel smoothly from 0 to 1.
        double adjusted = (magnitude - DEADBAND) / (1.0 - DEADBAND);

        if (SQUARE_INPUTS) {
            adjusted *= adjusted;
        }

        return Math.copySign(adjusted, input);
    }
}
