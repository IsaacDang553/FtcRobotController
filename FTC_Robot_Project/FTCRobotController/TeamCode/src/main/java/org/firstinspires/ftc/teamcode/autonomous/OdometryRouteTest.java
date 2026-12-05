package org.firstinspires.ftc.teamcode.autonomous;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import org.firstinspires.ftc.teamcode.MecanumDrive;
import org.firstinspires.ftc.teamcode.OdometryMotion;
import org.firstinspires.ftc.teamcode.OdometryMotion.Move;
import org.firstinspires.ftc.teamcode.OdometryMotion.Result;

/** An L-shaped test with one pose origin for the entire route. */
@Disabled
@Autonomous(name = "Robot - Odometry Route Test", group = "Odometry")
public final class OdometryRouteTest extends LinearOpMode {
    private static final Pose2d ORIGIN = new Pose2d(0, 0, 0);
    private static final String COMPLETE = "Route complete - within tolerance";
    private static final Move[] ROUTE = {
            Move.drive("Drive 24 in forward", 24, 0, 0, 1, 0, true),
            Move.turnTo("Turn 90 deg left", 90, 24, 0),
            Move.drive("Drive toward second mark", 24, 24, 90, 0, 1, true),
            Move.turnTo("Turn 90 deg right", 0, 24, 24)
    };

    @Override
    public void runOpMode() throws InterruptedException {
        MecanumDrive drive = new MecanumDrive(hardwareMap, ORIGIN, true);
        OdometryMotion motion = new OdometryMotion(this, drive);
        telemetry.setMsTransmissionInterval(100);
        telemetry.addLine("Forward 24 in, left 90 deg, forward to second mark, right 90 deg.");
        telemetry.addLine("Mark the chassis center. Intake points along the first leg.");
        telemetry.addLine("START runs the route once. Expected end X 24, Y 24, heading 0 deg.");
        telemetry.update();
        waitForStart();
        if (isStopRequested()) {
            return;
        }

        Result last = null;
        String status = COMPLETE;
        int leg = 0;
        for (int i = 0; i < ROUTE.length && opModeIsActive(); i++) {
            leg = i + 1;
            int currentLeg = leg;
            last = motion.run(ROUTE[i], () -> false,
                    reading -> show(currentLeg, reading.status, reading));
            if (!last.complete) {
                status = "Route stopped on leg " + leg + " - " + last.status;
                break;
            }
        }

        while (opModeIsActive() && last != null) {
            show(leg, status, last);
            sleep(100);
        }
    }

    private void show(int leg, String status, Result result) {
        telemetry.addData("Status", status);
        telemetry.addData("Leg", "%d/%d %s", leg, ROUTE.length, result.move.label);
        telemetry.addData("Target X / Y / heading", "%.0f in / %.0f in / %.0f deg",
                result.move.targetX, result.move.targetY, result.move.headingDegrees);
        telemetry.addData("X / Y / heading", "%+.2f in / %+.2f in / %+.1f deg",
                result.pose.position.x, result.pose.position.y, Math.toDegrees(result.pose.heading.toDouble()));
        telemetry.addData("Position error (in)", "%.2f", result.endpointError());
        telemetry.update();
    }
}
