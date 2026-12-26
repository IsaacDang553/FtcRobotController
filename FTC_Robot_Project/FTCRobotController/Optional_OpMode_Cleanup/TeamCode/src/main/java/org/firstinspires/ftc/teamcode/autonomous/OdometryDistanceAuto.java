package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.MecanumDrive;

/** A single 24-inch move measured by the two odometry pods. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled // Superseded diagnostic; remove this annotation to restore.
@Autonomous(name = "Robot - Odometry Distance Test", group = "Odometry")
public class OdometryDistanceAuto extends LinearOpMode {
    enum Direction {
        FORWARD("forward", new Vector2d(1, 0), 0.25, 0.12, 0.035, 0.4),
        LEFT("left", new Vector2d(0, 1), 0.45, 0.24, 0.045, 0.6);

        final String label;
        final Vector2d axis;
        final double maxPower;
        final double minPower;
        final double positionGain;
        final double brakeMargin;

        Direction(String label, Vector2d axis, double maxPower, double minPower,
                  double positionGain, double brakeMargin) {
            this.label = label;
            this.axis = axis;
            this.maxPower = maxPower;
            this.minPower = minPower;
            this.positionGain = positionGain;
            this.brakeMargin = brakeMargin;
        }
    }

    private static final double TARGET_INCHES = 24.0;
    private static final double RAMP_POWER_PER_SECOND = 0.50;
    private static final double HEADING_KP = 0.018;
    private static final double MAX_TURN_POWER = 0.06;
    private static final double TIMEOUT_SECONDS = 10.0;
    private static final double PROGRESS_WINDOW_SECONDS = 1.5;

    private static final PoseVelocity2d STOPPED =
            new PoseVelocity2d(new Vector2d(0, 0), 0);

    private final Direction direction;

    public OdometryDistanceAuto() {
        this(Direction.FORWARD);
    }

    OdometryDistanceAuto(Direction direction) {
        this.direction = direction;
    }

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0), true);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addData("Target", "%.1f in %s", TARGET_INCHES, direction.label);
        telemetry.addLine("Mark your starting point. START moves once. Front is the intake end.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        String status;
        try {
            // The first sensor sample defines the origin and initial heading.
            drive.updatePoseEstimate();
            status = driveToDistance(drive);
            if (status.equals("Braking")) {
                drive.setDrivePowers(STOPPED);
                status = recordStoppedPose(drive);
            }
        } catch (IllegalStateException e) {
            status = "Aborted - " + e.getMessage();
        } finally {
            drive.setDrivePowers(STOPPED);
        }

        while (opModeIsActive()) {
            show(status, drive.localizer.getPose(), 0, 0);
            sleep(100);
        }
    }

    private String driveToDistance(MecanumDrive drive) {
        ElapsedTime timer = new ElapsedTime();
        double checkpointTime = 0;
        double checkpointDistance = 0;
        while (opModeIsActive()) {
            drive.updatePoseEstimate();
            if (isStopRequested() || Thread.currentThread().isInterrupted()) {
                break;
            }

            Pose2d pose = drive.localizer.getPose();
            if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                    || !Double.isFinite(pose.heading.toDouble())) {
                return "Aborted - invalid pose";
            }
            double heading = Math.toDegrees(pose.heading.toDouble());
            double distance = distanceTraveled(pose);
            double remaining = TARGET_INCHES - distance;
            double elapsed = timer.seconds();
            if (Math.abs(heading) >= 8.0) {
                return "Aborted - heading changed by 8 degrees";
            }
            if (distance < -1.0 || Math.abs(crossTrackOffset(pose)) > 4.0) {
                return "Aborted - robot moved off course";
            }
            if (remaining <= direction.brakeMargin) {
                return "Braking";
            }
            if (elapsed >= TIMEOUT_SECONDS) {
                return "Aborted - time limit";
            }
            if (elapsed - checkpointTime >= PROGRESS_WINDOW_SECONDS) {
                if (distance - checkpointDistance < 0.25) {
                    return "Aborted - little movement toward target";
                }
                checkpointDistance = distance;
                checkpointTime = elapsed;
            }

            double requestedPower = Math.max(direction.minPower, direction.positionGain * remaining);
            double movePower = Math.min(requestedPower,
                    Math.min(direction.maxPower, RAMP_POWER_PER_SECOND * elapsed));
            double turnLimit = Math.min(MAX_TURN_POWER, 0.5 * movePower);
            double turnPower = Math.max(-turnLimit, Math.min(turnLimit, -HEADING_KP * heading));
            drive.setDrivePowers(new PoseVelocity2d(
                    new Vector2d(direction.axis.x * movePower, direction.axis.y * movePower), turnPower));
            show("Driving", pose, movePower, turnPower);
            sleep(20);
        }
        return "Stopped";
    }

    private String recordStoppedPose(MecanumDrive drive) {
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < 0.6) {
            drive.updatePoseEstimate();
            sleep(20);
        }
        Pose2d pose = drive.localizer.getPose();
        boolean inTolerance = Math.abs(TARGET_INCHES - distanceTraveled(pose)) <= 0.75
                && Math.abs(crossTrackOffset(pose)) <= 1.0
                && Math.abs(Math.toDegrees(pose.heading.toDouble())) <= 2.0;
        return inTolerance ? "Complete - measured pose within tolerance" : "Stopped - review final pose";
    }

    private double distanceTraveled(Pose2d pose) {
        return direction.axis.x * pose.position.x + direction.axis.y * pose.position.y;
    }

    private double crossTrackOffset(Pose2d pose) {
        return direction.axis.x * pose.position.y - direction.axis.y * pose.position.x;
    }

    private void show(String status, Pose2d pose, double movePower, double turnPower) {
        telemetry.addData("Status", status);
        telemetry.addData("Target / remaining (in)", "%.1f %s / %+.2f",
                TARGET_INCHES, direction.label, TARGET_INCHES - distanceTraveled(pose));
        telemetry.addData("X forward (in)", "%+.2f", pose.position.x);
        telemetry.addData("Y left (in)", "%+.2f", pose.position.y);
        telemetry.addData("Heading (deg)", "%+.2f", Math.toDegrees(pose.heading.toDouble()));
        telemetry.addData("Movement / turn power", "%.2f / %+.2f", movePower, turnPower);
        telemetry.update();
    }
}
