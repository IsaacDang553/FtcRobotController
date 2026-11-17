package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;

@Autonomous(name = "Advanced - Route Auto", group = "Advanced")
public final class AdvancedRouteAuto extends LinearOpMode {
    private MecanumDrive drive;
    private AprilTagAim aim;
    private FlywheelShooter shooter;
    private double start;
    private double shotRpm;
    private String motionStatus = "";

    @Override
    public void runOpMode() throws InterruptedException {
        String outcome;
        try {
            aim = null;
            shooter = null;
            motionStatus = "";
            shotRpm = AdvancedSettings.SHOT_RPM;
            drive = new MecanumDrive(hardwareMap, AdvancedRoutes.START, true);
            telemetry.setMsTransmissionInterval(100);
            AdvancedRoutes.Choice choice = selectRoute();
            waitForStart();
            if (isStopRequested()) {
                return;
            }
            start = seconds();
            AdvancedRoutes route = new AdvancedRoutes(choice);
            drive.updatePoseEstimate();
            drive.localizer.setPose(AdvancedRoutes.START);
            outcome = runRoute(choice, route);
        } catch (IllegalArgumentException | IllegalStateException failure) {
            outcome = "Stopped: " + failure.getMessage();
        } finally {
            stopOutputs();
        }
        while (opModeIsActive()) {
            telemetry.addData("Route result", outcome);
            telemetry.addData("Last motion", motionStatus);
            if (drive != null) {
                showPose(drive.localizer.getPose());
            }
            telemetry.update();
            sleep(100);
        }
    }

    private AdvancedRoutes.Choice selectRoute() {
        AdvancedRoutes.Choice choice = AdvancedRoutes.Choice.STRAIGHT;
        while (opModeInInit()) {
            if (gamepad1.dpad_left) {
                choice = AdvancedRoutes.Choice.STRAIGHT;
            } else if (gamepad1.dpad_up) {
                choice = AdvancedRoutes.Choice.SPLINE_LEFT;
            } else if (gamepad1.dpad_down) {
                choice = AdvancedRoutes.Choice.SPLINE_RIGHT;
            } else if (gamepad1.dpad_right) {
                choice = AdvancedRoutes.Choice.SCORE_AND_PARK;
            }
            if (choice == AdvancedRoutes.Choice.SCORE_AND_PARK && AdvancedSettings.ENABLE_AUTO_FEED
                    && shooter == null) {
                shooter = FlywheelShooter.open(hardwareMap, true);
                if (shooter.canFeed() && shooter.validRpm(shotRpm)) {
                    aim = AprilTagAim.open(hardwareMap);
                }
            }
            telemetry.addLine("D-pad left straight | up/down S-curve L/R | right score and park");
            telemetry.addData("Selected", choice.label);
            if (choice == AdvancedRoutes.Choice.SCORE_AND_PARK) {
                telemetry.addData("Scoring", shotAvailable() ? "One automatic feed after aim and RPM"
                        : "Dry run with drive only");
            }
            telemetry.addLine("Set fork forward at the taped start. START runs once. BACK cancels.");
            telemetry.update();
            sleep(40);
        }
        return choice;
    }

    private String runRoute(AdvancedRoutes.Choice choice, AdvancedRoutes route) {
        boolean scoringRoute = choice == AdvancedRoutes.Choice.SCORE_AND_PARK;
        boolean score = scoringRoute && shotAvailable();
        MotionFollower approach = new MotionFollower(route.approach, route.approachEnd);
        if (!follow(choice.label, approach, score)) {
            return "Approach stopped: " + motionStatus;
        }
        if (!scoringRoute) {
            return "Path complete";
        }

        String shot = score ? shootAt(route.approachEnd) : "Dry run";
        if (shooter != null) {
            shooter.stop();
        }
        if (!running()) {
            return shot + " | " + stoppedReason();
        }
        Pose2d here = drive.localizer.getPose();
        MotionFollower park = new MotionFollower(AdvancedRoutes.line(here, route.park), route.park);
        return follow("Park", park, false) ? shot + " | Park complete" : shot + " | Park stopped: " + motionStatus;
    }

    private boolean follow(String label, MotionFollower follower, boolean spinUp) {
        while (running() && !follower.finished()) {
            PoseVelocity2d velocity = drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            long now = System.nanoTime();
            double time = now * 1e-9;
            PoseVelocity2d command = follower.update(pose, velocity, time);
            if (!running()) {
                break;
            }
            drive.setDrivePowers(command);
            if (spinUp) {
                aim.update(now, pose, velocity.angVel, false);
                shooter.update(time, shotRpm, false, false);
            }
            motionStatus = follower.status();
            Pose2d target = follower.reference();
            telemetry.addData("Leg", "%s | %s", label, motionStatus);
            telemetry.addData("Reference X / Y / heading", "%.2f / %.2f / %.1f deg",
                    target.position.x, target.position.y, Math.toDegrees(target.heading.toDouble()));
            telemetry.addData("Tracking error", "%.2f in", target.position.minus(pose.position).norm());
            if (spinUp) {
                aim.show(telemetry);
                shooter.show(telemetry);
            }
            showPose(pose);
            telemetry.update();
            sleep(20);
        }
        drive.setDrivePowers(MotionFollower.STOPPED);
        if (!running()) {
            motionStatus = stoppedReason();
            return false;
        }
        return follower.succeeded();
    }

    private String shootAt(Pose2d staging) {
        double deadline = seconds() + 4.0;
        int priorPulses = shooter.pulses();
        boolean cycleStarted = false;
        while (running() && seconds() < deadline && !shooter.faulted()) {
            PoseVelocity2d velocity = drive.updatePoseEstimate();
            Pose2d pose = drive.localizer.getPose();
            if (!MotionFollower.valid(pose, velocity)) {
                throw new IllegalStateException("Odometry pose or velocity unavailable during aim");
            }
            long now = System.nanoTime();
            aim.update(now, pose, velocity.angVel, true);
            Vector2d error = staging.position.minus(pose.position);
            if (error.norm() > 3) {
                return "Shot skipped; chassis drifted";
            }
            double distance = error.norm();
            double holdPower = Math.min(0.23, Math.max(0.16, 0.12 * distance));
            Vector2d hold = distance <= 0.65 ? MotionFollower.ZERO
                    : pose.heading.inverse().times(error.times(holdPower / distance));
            boolean permit = aim.aimed() && hold.norm() == 0 && MotionFollower.still(velocity);
            if (!running()) {
                break;
            }
            drive.setDrivePowers(MotionFollower.limit(hold, aim.turn(), 0.36));
            shooter.update(now * 1e-9, shotRpm, permit, permit && !cycleStarted);
            cycleStarted |= shooter.feeding();
            if (cycleStarted && !shooter.feeding()) {
                return shooter.pulses() > priorPulses ? "Feed pulse complete" : "Feed interrupted";
            }
            aim.show(telemetry);
            shooter.show(telemetry);
            showPose(pose);
            telemetry.update();
            sleep(20);
        }
        return shooter.pulses() > priorPulses ? "Feed pulse complete" : "Shot skipped; aim or RPM unavailable";
    }

    private boolean shotAvailable() {
        return AdvancedSettings.ENABLE_AUTO_FEED && shooter != null && shooter.canFeed()
                && shooter.validRpm(shotRpm) && aim != null && aim.hasCamera();
    }

    private boolean running() {
        return opModeIsActive() && !gamepad1.back && seconds() - start < 26.5;
    }

    private String stoppedReason() {
        return seconds() - start >= 26.5 ? "Autonomous time limit" : "Canceled";
    }

    private static double seconds() {
        return System.nanoTime() * 1e-9;
    }

    private void showPose(Pose2d pose) {
        telemetry.addData("Pose X / Y / heading", "%.2f / %.2f / %.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
    }

    private void stopOutputs() {
        try {
            if (drive != null) {
                drive.setDrivePowers(MotionFollower.STOPPED);
            }
        } finally {
            try {
                if (shooter != null) {
                    shooter.stop();
                }
            } finally {
                if (aim != null) {
                    aim.close();
                }
            }
        }
    }
}
