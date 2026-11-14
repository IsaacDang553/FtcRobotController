package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import java.util.Arrays;

/**
 * FTC SDK 12 + your installed Road Runner 1.0.x MecanumDrive and Localizer.
 * Default PREVIEW: no hardware is mapped. This is not a Blocks strafe fix.
 *
 * INIT only: LEFT=RED, RIGHT=BLUE, UP/DOWN=start delay 0..5 seconds in 0.5 steps.
 * X toggles a simulated drive timeout in preview mode. START runs the selection.
 * No gamepad input is read during the running autonomous mission.
 *
 * Field-center frame (inches): X=right in the audience view, Y=away from audience;
 * heading 0 faces +X and positive heading is CCW. FRONT is the open forks.
 * NOMINAL 18x18 robot: RED A4 (-63,12,0) -> (-57,12,0) -> (-57,36,0).
 * BLUE is a 180-degree rotation: F3 (63,-12,pi) -> (57,-12,pi) -> (57,-36,pi).
 * These are proposed measurements, not verified field trajectories. Update the
 * footprint, start reference, loading-zone geometry and routes after measuring.
 *
 * Uses only the four drive motors and the IMU through MecanumDrive. No intake,
 * loader, launcher, webcam, color sensor or pod is mapped by this file.
 * A legal match start must still contact four allocated POLLEN preloads.
 * A pose estimate cannot certify scoring, physical clearance or robot legality.
 */
@Disabled // Route preview for later; hardware stays blocked by its existing gates.
@Autonomous(name = "Robot - Alliance Parking (preview default)", group = "Preparation")
public class AllianceParkingAuto extends LinearOpMode {
    private static final boolean USE_HARDWARE = false;
    private static final boolean DRIVE_SETTINGS_VERIFIED = false;
    private static final boolean FIELD_ROUTE_MEASURED = false;

    // Nominal dimensions. Include the entire robot in its actual running footprint.
    static final double FIELD_HALF = 72;
    static final double ROBOT_LENGTH = 18, ROBOT_WIDTH = 18;
    static final double RED_START_Y = 12, LEAVE_DISTANCE = 6, PARK_SHIFT = 24;
    static final double LOADING_DEPTH = 11, LOADING_WIDTH = 23, RED_LOADING_CENTER_Y = 36;
    private static final double ROUTE_SPEED = 8;
    private static final double AUTO_LIMIT = 28, LEG_LIMIT = 6;
    private static final double SETTLE_MIN = 0.25, SETTLE_LIMIT = 0.75;
    private static final double POSITION_TOLERANCE = 1, HEADING_TOLERANCE = Math.toRadians(4);
    private static final double END_WALL_GAP = 2, PARK_CORNER_INSET = 1;
    private static final double RUNTIME_BOUND_TOLERANCE = 1;

    enum Alliance { RED, BLUE }
    enum Phase { WAITING, FOLLOWING, SETTLING, DONE, ABORTED }

    @Override public void runOpMode() throws InterruptedException {
        DriveIO io = null;
        try {
            if (hardwareMode()) {
                if (!driveSettingsVerified() || !fieldRouteMeasured()) {
                    blocked("Hardware blocked: match the working Blocks drive, finish RR tuning, and measure the route.");
                    return;
                }
                String problem = tuningProblem();
                if (problem != null) { blocked(problem); return; }
                HardwareIO real = new HardwareIO();
                io = real; // Keep a reference even if initialization only partly succeeds.
                real.initialize();
            } else io = new PreviewIO();

            Alliance choice = Alliance.RED;
            double delay = 0;
            boolean timeoutPreview = false, oldUp = false, oldDown = false, oldX = false;
            telemetry.setMsTransmissionInterval(100);
            while (opModeInInit()) {
                if (gamepad1.dpad_left && !gamepad1.dpad_right) choice = Alliance.RED;
                if (gamepad1.dpad_right && !gamepad1.dpad_left) choice = Alliance.BLUE;
                if (gamepad1.dpad_up && !oldUp) delay = Math.min(5, delay + 0.5);
                if (gamepad1.dpad_down && !oldDown) delay = Math.max(0, delay - 0.5);
                if (!hardwareMode() && gamepad1.x && !oldX) timeoutPreview = !timeoutPreview;
                oldUp = gamepad1.dpad_up; oldDown = gamepad1.dpad_down; oldX = gamepad1.x;
                Plan plan = new Plan(choice);
                telemetry.addData("Mode", hardwareMode() ? "HARDWARE: START will drive" : "PREVIEW: no hardware mapped");
                telemetry.addLine("INIT: LEFT=red RIGHT=blue; UP/DOWN=delay. X=preview timeout.");
                telemetry.addData("Alliance / delay", "%s / %.1f s", choice, delay);
                telemetry.addData("Simulated timeout", timeoutPreview);
                showPlan(plan);
                telemetry.addData("Plan check", plan.problem() == null ? "nominal geometry passes" : plan.problem());
                telemetry.addLine("No motion in INIT. Match start still needs four POLLEN preloads.");
                telemetry.update(); sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;
            Plan plan = new Plan(choice);
            String problem = plan.problem();
            if (problem != null) { blocked(problem); return; }
            if (io instanceof PreviewIO) ((PreviewIO) io).simulateTimeout = timeoutPreview;
            double began = now();
            Mission mission = new Mission(io, plan, delay, began);
            while (opModeIsActive() && !mission.terminal()) {
                double t = now();
                io.service(t);
                mission.tick(t);
                showMission(mission, io, t - began);
                sleep(15);
            }
            io.stopDrive();
            while (opModeIsActive()) {
                showMission(mission, io, now() - began); sleep(100);
            }
        } catch (RuntimeException e) {
            if (io != null) io.stopDrive();
            blocked("Stopped: " + e.toString());
        } finally { if (io != null) io.stopDrive(); }
    }

    private void blocked(String reason) throws InterruptedException {
        while (!isStopRequested()) {
            telemetry.addData("NOT RUNNING", reason); telemetry.update(); sleep(100);
        }
    }
    private void showPlan(Plan p) {
        telemetry.addData("Field start X/Y/deg", poseText(p.start));
        telemetry.addData("Leave waypoint", poseText(p.goals[0]));
        telemetry.addData("Parking waypoint", poseText(p.goals[1]));
    }
    private void showMission(Mission m, DriveIO io, double elapsed) {
        telemetry.addData("Mode / alliance", "%s / %s", hardwareMode() ? "HARDWARE" : "PREVIEW", m.plan.alliance);
        telemetry.addData("Phase / elapsed", "%s / %.1f s", m.phase, elapsed);
        telemetry.addData("Leg / result", "%d of 2 / %s", Math.min(2, m.leg + 1), m.message);
        telemetry.addData("Estimated pose X/Y/deg", poseText(io.pose()));
        telemetry.addData("Estimated wall clearance", "%.2f in", wallGap(io.pose()));
        telemetry.addData("Estimated parking corner inside zone", parked(io.pose(), m.plan.alliance));
        telemetry.addLine("Geometry is estimated. Confirm actual position and clearance on the field.");
        telemetry.update();
    }
    private static String poseText(Pose2d p) {
        return String.format(java.util.Locale.US, "%.2f / %.2f / %.1f", p.position.x, p.position.y,
                Math.toDegrees(p.heading.toDouble()));
    }

    static final class Plan {
        final Alliance alliance;
        final Pose2d start;
        final Pose2d[] goals;
        Plan(Alliance alliance) {
            this.alliance = alliance;
            double x = -FIELD_HALF + ROBOT_LENGTH / 2;
            Pose2d redStart = new Pose2d(x, RED_START_Y, 0);
            Pose2d redLeave = new Pose2d(x + LEAVE_DISTANCE, RED_START_Y, 0);
            Pose2d redPark = new Pose2d(x + LEAVE_DISTANCE, RED_START_Y + PARK_SHIFT, 0);
            start = transform(redStart, alliance);
            goals = new Pose2d[] {transform(redLeave, alliance), transform(redPark, alliance)};
        }
        String problem() {
            if (alliance == null) return "Choose RED or BLUE";
            for (Pose2d p : new Pose2d[] {start, goals[0], goals[1]})
                if (!inside(p, alliance, 1e-6)) return "A planned robot footprint is outside the field/alliance half";
            if (Math.abs(wallGap(start)) > 0.01) return "Planned start does not touch the perimeter";
            if (parked(start, alliance)) return "Planned start overlaps the loading zone";
            if (!endGeometry(goals[1], alliance)) return "Planned endpoint lacks parking overlap or wall clearance";
            return null;
        }
    }

    interface DriveIO {
        void setStart(Pose2d p);
        void beginDrive(Pose2d goal, double now);
        void service(double now);
        Pose2d pose();
        boolean finished();
        void stopDrive();
    }

    /** Nonblocking mission runner shared by preview and the actual RR follower. */
    static final class Mission {
        final DriveIO io;
        final Plan plan;
        final double started, delay;
        double legStarted, settledAt;
        int leg;
        Phase phase = Phase.WAITING;
        String message = "Waiting configured start delay";
        Mission(DriveIO io, Plan plan, double delay, double now) {
            this.io = io; this.plan = plan; this.delay = delay; started = now;
            io.stopDrive(); io.setStart(plan.start);
            if (!Double.isFinite(now) || !Double.isFinite(delay) || delay < 0 || delay > 5)
                abort("Invalid start time or delay");
            else if (plan.problem() != null) abort(plan.problem());
        }
        boolean terminal() { return phase == Phase.DONE || phase == Phase.ABORTED; }
        void tick(double now) {
            if (terminal()) return;
            if (!Double.isFinite(now) || now < started) { abort("Invalid mission clock"); return; }
            if (now - started >= AUTO_LIMIT) { abort("Autonomous time limit"); return; }
            if (!inside(io.pose(), plan.alliance, RUNTIME_BOUND_TOLERANCE)) {
                abort("Pose estimate outside the configured field/alliance bounds"); return;
            }
            if (phase == Phase.WAITING) {
                if (now - started >= delay) beginLeg(now);
                return;
            }
            if (now - legStarted >= LEG_LIMIT) { abort("Drive leg timed out"); return; }
            if (phase == Phase.FOLLOWING && io.finished()) {
                io.stopDrive(); settledAt = now; phase = Phase.SETTLING;
                message = "Drive stopped; checking endpoint";
            }
            if (phase == Phase.SETTLING && now - settledAt >= SETTLE_MIN) {
                if (near(io.pose(), plan.goals[leg])) {
                    if (++leg < plan.goals.length) beginLeg(now);
                    else if (endGeometry(io.pose(), plan.alliance)) {
                        io.stopDrive(); phase = Phase.DONE;
                        message = "Finished: estimated parking geometry passes; physically verify";
                    } else abort("Endpoint lacks estimated parking overlap or wall clearance");
                } else if (now - settledAt >= SETTLE_LIMIT) abort("Path ended outside endpoint tolerance");
            }
        }
        private void beginLeg(double now) {
            legStarted = now; phase = Phase.FOLLOWING;
            message = leg == 0 ? "Leaving the starting wall" : "Moving toward alliance loading zone";
            io.beginDrive(plan.goals[leg], now);
        }
        void abort(String reason) { phase = Phase.ABORTED; message = reason; io.stopDrive(); }
    }

    private final class HardwareIO implements DriveIO {
        private final DcMotorEx[] motors = new DcMotorEx[4];
        private MecanumDrive drive;
        private Action action;
        private boolean complete;
        void initialize() {
            // Physical FL, BL, FR, BR; retain the current Hub configuration names.
            String[] names = {"frontRight", "backRight", "backLeft", "frontLeft"};
            for (int i = 0; i < 4; i++) {
                motors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
                motors[i].setPower(0);
            }
            drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0));
        }
        @Override public void setStart(Pose2d p) {
            drive.updatePoseEstimate(); drive.localizer.setPose(p);
        }
        @Override public void beginDrive(Pose2d goal, double now) {
            stopDrive();
            action = drive.actionBuilder(pose()).strafeToLinearHeading(goal.position, goal.heading.toDouble(),
                    new MinVelConstraint(Arrays.asList(drive.defaultVelConstraint,
                            new TranslationalVelConstraint(ROUTE_SPEED)))).build();
        }
        @Override public void service(double now) {
            if (action == null) drive.updatePoseEstimate();
            else if (!action.run(new TelemetryPacket())) {
                action = null; stopMotors(); complete = true; drive.updatePoseEstimate();
            }
        }
        @Override public Pose2d pose() { return drive.localizer.getPose(); }
        @Override public boolean finished() { return complete; }
        @Override public void stopDrive() { action = null; complete = false; stopMotors(); }
        private void stopMotors() {
            for (DcMotorEx m : motors) if (m != null) {
                try { m.setPower(0); } catch (RuntimeException ignored) { }
            }
        }
    }

    /** Timing/sequence preview; does not model traction or physical obstacles. */
    static final class PreviewIO implements DriveIO {
        Pose2d current = new Pose2d(0, 0, 0), from, target;
        double began, duration;
        boolean active, complete, simulateTimeout;
        int drives;
        @Override public void setStart(Pose2d p) { current = p; drives = 0; }
        @Override public void beginDrive(Pose2d goal, double now) {
            from = current; target = goal; began = now; drives++;
            duration = Math.max(0.6, distance(from, goal) / ROUTE_SPEED + 0.4);
            active = true; complete = false;
        }
        @Override public void service(double now) {
            if (!active || simulateTimeout) return;
            double f = Math.max(0, Math.min(1, (now - began) / duration));
            current = new Pose2d(from.position.x + (target.position.x - from.position.x) * f,
                    from.position.y + (target.position.y - from.position.y) * f,
                    from.heading.toDouble() + angleError(target.heading.toDouble(), from.heading.toDouble()) * f);
            if (f >= 1) { active = false; complete = true; }
        }
        @Override public Pose2d pose() { return current; }
        @Override public boolean finished() { return complete; }
        @Override public void stopDrive() { active = false; complete = false; }
    }

    static Pose2d transform(Pose2d red, Alliance side) {
        return side == Alliance.BLUE ? new Pose2d(-red.position.x, -red.position.y,
                red.heading.toDouble() + Math.PI) : red;
    }
    static double[][] corners(Pose2d p) {
        double c = Math.cos(p.heading.toDouble()), s = Math.sin(p.heading.toDouble());
        double[][] result = new double[4][2];
        for (int i = 0; i < 4; i++) {
            double x = (i < 2 ? -1 : 1) * ROBOT_LENGTH / 2;
            double y = (i % 2 == 0 ? -1 : 1) * ROBOT_WIDTH / 2;
            result[i][0] = p.position.x + c * x - s * y;
            result[i][1] = p.position.y + s * x + c * y;
        }
        return result;
    }
    static boolean inside(Pose2d p, Alliance side, double tolerance) {
        if (p == null || side == null || !Double.isFinite(p.position.x) || !Double.isFinite(p.position.y)
                || !Double.isFinite(p.heading.toDouble())) return false;
        for (double[] q : corners(p)) {
            if (Math.abs(q[0]) > FIELD_HALF + tolerance || Math.abs(q[1]) > FIELD_HALF + tolerance) return false;
            if (side == Alliance.RED ? q[0] > tolerance : q[0] < -tolerance) return false;
        }
        return true;
    }
    static double wallGap(Pose2d p) {
        double gap = Double.POSITIVE_INFINITY;
        for (double[] q : corners(p)) gap = Math.min(gap, Math.min(FIELD_HALF - Math.abs(q[0]), FIELD_HALF - Math.abs(q[1])));
        return gap;
    }
    static boolean parked(Pose2d p, Alliance side) {
        if (!inside(p, side, 1e-6)) return false;
        // Sufficient, conservative overlap check: a body corner is INSIDE the
        // loading rectangle, with a margin. Some other legally parked poses
        // would fail this test; it is not a complete referee scoring algorithm.
        for (double[] q : corners(p)) {
            double x = side == Alliance.RED ? q[0] : -q[0];
            double y = side == Alliance.RED ? q[1] : -q[1];
            if (x >= -FIELD_HALF + PARK_CORNER_INSET && x <= -FIELD_HALF + LOADING_DEPTH - PARK_CORNER_INSET
                    && Math.abs(y - RED_LOADING_CENTER_Y) <= LOADING_WIDTH / 2 - PARK_CORNER_INSET) return true;
        }
        return false;
    }
    static boolean endGeometry(Pose2d p, Alliance side) {
        return parked(p, side) && wallGap(p) >= END_WALL_GAP;
    }
    static boolean near(Pose2d a, Pose2d b) {
        return distance(a, b) <= POSITION_TOLERANCE
                && Math.abs(angleError(a.heading.toDouble(), b.heading.toDouble())) <= HEADING_TOLERANCE;
    }
    static double distance(Pose2d a, Pose2d b) { return Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y); }
    static double angleError(double a, double b) { return Math.atan2(Math.sin(a - b), Math.cos(a - b)); }
    private static double now() { return System.nanoTime() * 1e-9; }
    private static boolean hardwareMode() { return USE_HARDWARE; }
    private static boolean driveSettingsVerified() { return DRIVE_SETTINGS_VERIFIED; }
    private static boolean fieldRouteMeasured() { return FIELD_ROUTE_MEASURED; }
    static String tuningProblem() {
        MecanumDrive.Params p = MecanumDrive.PARAMS;
        double[] positive = {p.inPerTick, p.lateralInPerTick, p.trackWidthTicks, p.kV, p.maxWheelVel,
                p.maxProfileAccel, -p.minProfileAccel, p.maxAngVel, p.maxAngAccel,
                p.axialGain, p.lateralGain, p.headingGain};
        for (double v : positive) if (!Double.isFinite(v) || v <= 0)
            return "Finish Road Runner scales, feedforward, constraints and position gains before hardware mode";
        double[] nonnegative = {p.kS, p.kA, p.axialVelGain, p.lateralVelGain, p.headingVelGain};
        for (double v : nonnegative) if (!Double.isFinite(v) || v < 0) return "Invalid Road Runner gain";
        return null;
    }
}
