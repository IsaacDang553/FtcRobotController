package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@TeleOp(name = "Advanced - Aim and Drive", group = "Advanced")
public final class AdvancedAimTeleOp extends LinearOpMode {
    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, AdvancedRoutes.START, true);
        AprilTagAim aim = AprilTagAim.open(hardwareMap);
        FlywheelShooter shooter = null;
        try {
            shooter = FlywheelShooter.open(hardwareMap, true);
            double nearRpm = AdvancedSettings.SHOT_RPM;
            double farRpm = AdvancedSettings.FAR_SHOT_RPM;
            double shotRpm = nearRpm;
            String preset = "Near";
            telemetry.setMsTransmissionInterval(100);
            telemetry.addLine("G1 LB aim | RB slow | X save pose | Y return | BACK stop");
            telemetry.addLine("G2 RB toggles RPM hold | B stops flywheel | D-pad L/R near/far");
            telemetry.addLine("G2 A aimed shot | Y manual shot");
            aim.show(telemetry);
            shooter.show(telemetry);
            telemetry.update();
            waitForStart();

            Pose2d saved = null;
            MotionFollower returning = null;
            String returnStatus = "X saves the current pose";
            boolean lastSave = gamepad1.x;
            boolean lastReturn = gamepad1.y;
            boolean lastAimedShot = gamepad2.a;
            boolean lastManualShot = gamepad2.y;
            boolean manualShot = false;
            FlywheelToggle spinToggle = new FlywheelToggle();

            while (opModeIsActive() && !gamepad1.back) {
                PoseVelocity2d velocity = drive.updatePoseEstimate();
                Pose2d pose = drive.localizer.getPose();
                if (!MotionFollower.valid(pose, velocity)) {
                    throw new IllegalStateException("Odometry pose or velocity unavailable");
                }
                long now = System.nanoTime();
                double seconds = now * 1e-9;
                Vector2d stick = new Vector2d(shape(-gamepad1.left_stick_y), shape(-gamepad1.left_stick_x));
                double turnStick = shape(-gamepad1.right_stick_x);
                boolean manualInput = stick.norm() > 0 || turnStick != 0;
                boolean neutral = !manualInput && MotionFollower.still(velocity);

                if (returning != null && (manualInput || gamepad1.left_bumper)) {
                    returning = null;
                    returnStatus = "Driver took control";
                }
                if (gamepad1.x && !lastSave && neutral && returning == null && !gamepad1.left_bumper) {
                    saved = pose;
                    returnStatus = "Pose saved";
                }
                if (gamepad1.y && !lastReturn && saved != null && neutral
                        && returning == null && !gamepad1.left_bumper) {
                    returning = new MotionFollower(AdvancedRoutes.line(pose, saved), saved);
                }
                lastSave = gamepad1.x;
                lastReturn = gamepad1.y;

                boolean drivingReturn = returning != null;
                boolean aimHeld = gamepad1.left_bumper && turnStick == 0 && !drivingReturn;
                aim.update(now, pose, velocity.angVel, aimHeld);
                PoseVelocity2d command;
                if (drivingReturn) {
                    command = returning.update(pose, velocity, seconds);
                    returnStatus = returning.status();
                    if (returning.finished()) {
                        returning = null;
                    }
                } else {
                    double speed = gamepad1.right_bumper ? 0.30 : 0.70;
                    if (aimHeld && aim.canSteer()) {
                        command = MotionFollower.limit(stick.times(speed), aim.turn(), speed);
                    } else {
                        double turn = turnStick * 0.70;
                        double scale = speed / Math.max(1, Math.abs(stick.x) + Math.abs(stick.y) + Math.abs(turn));
                        command = new PoseVelocity2d(stick.times(scale), turn * scale);
                    }
                }

                if (!shooter.feeding()) {
                    if (gamepad2.dpad_left && shooter.validRpm(nearRpm)) {
                        shotRpm = nearRpm;
                        preset = "Near";
                    } else if (gamepad2.dpad_right && shooter.validRpm(farRpm)) {
                        shotRpm = farRpm;
                        preset = "Far";
                    }
                }
                boolean spinEnabled = spinToggle.update(gamepad2.right_bumper, gamepad2.b);
                boolean aimedRequest = gamepad2.a && !lastAimedShot;
                boolean manualRequest = gamepad2.y && !lastManualShot;
                lastAimedShot = gamepad2.a;
                lastManualShot = gamepad2.y;
                boolean fire = aimedRequest || manualRequest;
                if (fire && !shooter.feeding()) {
                    manualShot = manualRequest && !aimedRequest;
                }
                boolean permit = neutral && !drivingReturn
                        && (manualShot ? !gamepad1.left_bumper : aimHeld && aim.aimed());
                if (!opModeIsActive() || gamepad1.back) {
                    break;
                }
                drive.setDrivePowers(command);
                shooter.update(seconds, spinEnabled ? shotRpm : 0, permit, fire && !gamepad2.b);
                telemetry.addData("X / Y / heading", "%.2f / %.2f / %.1f deg",
                        pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
                telemetry.addData("Save / return", returnStatus);
                telemetry.addData("Preset", "%s %.0f RPM | %s", preset, shotRpm,
                        spinEnabled ? "Spin requested" : "Off");
                aim.show(telemetry);
                shooter.show(telemetry);
                telemetry.update();
                sleep(20);
            }
        } catch (IllegalArgumentException | IllegalStateException failure) {
            if (!isStopRequested()) {
                telemetry.addData("Stopped", failure.getMessage());
                telemetry.update();
            }
        } finally {
            try {
                drive.setDrivePowers(MotionFollower.STOPPED);
            } finally {
                try {
                    if (shooter != null) {
                        shooter.stop();
                    }
                } finally {
                    aim.close();
                }
            }
        }
    }

    private static double shape(double input) {
        double magnitude = Math.abs(input);
        return magnitude <= 0.06 ? 0 : Math.copySign((magnitude - 0.06) / 0.94, input);
    }
}
