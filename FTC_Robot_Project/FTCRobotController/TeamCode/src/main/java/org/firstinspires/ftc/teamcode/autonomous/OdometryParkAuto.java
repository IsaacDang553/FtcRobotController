package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.OdometryMotion;
import org.firstinspires.ftc.teamcode.OdometryMotion.Move;
import org.firstinspires.ftc.teamcode.OdometryMotion.Result;

import java.util.function.BooleanSupplier;

/** Uses the measured pods to practice LEAVE and PARK from the mirrored field starts. */
@Autonomous(name = "Robot - Odometry Leave and Park", group = "Odometry")
public final class OdometryParkAuto extends LinearOpMode {
    private static final double RUN_LIMIT_SECONDS = 28.0;
    private static final String COMPLETE = "Route complete - check actual wall gap and zone overlap";

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0), true);
        OdometryMotion motion = new OdometryMotion(this, drive);
        AllianceParkingAuto.Alliance alliance = AllianceParkingAuto.Alliance.RED;
        telemetry.setMsTransmissionInterval(100);
        AllianceParkingAuto.Plan plan = new AllianceParkingAuto.Plan(alliance);
        while (opModeInInit()) {
            if (gamepad1.dpad_left != gamepad1.dpad_right) {
                AllianceParkingAuto.Alliance selected = gamepad1.dpad_left ? AllianceParkingAuto.Alliance.RED
                        : AllianceParkingAuto.Alliance.BLUE;
                if (selected != alliance) {
                    alliance = selected;
                    plan = new AllianceParkingAuto.Plan(alliance);
                }
            }
            telemetry.addData("Alliance", alliance);
            telemetry.addLine("D-pad LEFT Red / RIGHT Blue");
            telemetry.addLine(alliance == AllianceParkingAuto.Alliance.RED
                    ? "Start at the wall in A4. Loading zone is A5."
                    : "Start at the wall in F3. Loading zone is F2.");
            telemetry.addLine("Center on the tile, rear at wall, forks toward the field.");
            telemetry.addLine("START drives 6 in forward, then 24 in left.");
            showPose("Start X / Y / heading", plan.start);
            showPose("Park target X / Y / heading", plan.goals[1]);
            telemetry.update();
            sleep(30);
        }
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        String problem = plan.problem();
        if (problem != null) {
            show("Aborted - " + problem, plan.start);
            return;
        }

        drive.localizer.setPose(plan.start);
        AllianceParkingAuto.Plan route = plan;
        Move[] steps = {
                moveTo("Leaving wall", route.start, route.goals[0], true),
                moveTo("Entering loading zone", route.goals[0], route.goals[1], false)
        };
        ElapsedTime runTimer = new ElapsedTime();
        BooleanSupplier timedOut = () -> runTimer.seconds() >= RUN_LIMIT_SECONDS;
        String status = COMPLETE;
        int leg = 0;
        for (Move step : steps) {
            int currentLeg = ++leg;
            Result result = motion.run(step, timedOut,
                    reading -> {
                        addLegTelemetry(route, currentLeg, step.label + " - " + reading.status, reading.pose);
                        telemetry.update();
                    });
            if (!result.complete) {
                status = timedOut.getAsBoolean() ? "Aborted - route time limit" : result.status;
                break;
            }
        }
        Pose2d finalPose = drive.localizer.getPose();
        double wallGap = AllianceParkingAuto.wallGap(finalPose);
        boolean zoneOverlap = AllianceParkingAuto.parked(finalPose, route.alliance);
        if (COMPLETE.equals(status) && !AllianceParkingAuto.endGeometry(finalPose, route.alliance)) {
            status = "Stopped - estimated parking pose needs review";
        }
        while (opModeIsActive()) {
            addLegTelemetry(route, leg, status, finalPose);
            telemetry.addData("Estimated wall clearance", "%.2f in", wallGap);
            telemetry.addData("Estimated zone overlap", zoneOverlap ? "Yes" : "Check");
            telemetry.update();
            sleep(100);
        }
    }

    private static Move moveTo(String label, Pose2d start, Pose2d target, boolean forwardDrive) {
        return Move.drive(label, target.position.x, target.position.y, Math.toDegrees(target.heading.toDouble()),
                target.position.x - start.position.x, target.position.y - start.position.y, forwardDrive);
    }

    private void show(String status, Pose2d pose) {
        telemetry.addData("Status", status);
        showPose("Field X / Y / heading", pose);
        telemetry.update();
    }

    private void addLegTelemetry(AllianceParkingAuto.Plan plan, int leg, String status, Pose2d pose) {
        telemetry.addData("Alliance", plan.alliance);
        telemetry.addData("Leg", "%d/2", leg);
        telemetry.addData("Status", status);
        showPose("Target X / Y / heading", plan.goals[leg - 1]);
        showPose("Field X / Y / heading", pose);
    }

    private void showPose(String label, Pose2d pose) {
        telemetry.addData(label, "%+.2f in / %+.2f in / %+.1f deg",
                pose.position.x, pose.position.y, Math.toDegrees(pose.heading.toDouble()));
    }
}
