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
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import java.util.Arrays;

/**
 * FTC SDK 12 + the installed Road Runner 1.0.x MecanumDrive/Localizer package.
 * PREVIEW IS THE DEFAULT: no motors, sensors, camera or servos are mapped.
 * INIT D-pad left/right selects a simulated success, missing ball or drive timeout.
 * START previews the exact same mission state machine used by hardware mode.
 *
 * Hardware mode: planned approach -> slow intake pass -> stable yellow detection
 * -> brief intake capture -> drive to staging pose -> STOP. Stops on timeouts,
 * invalid pose/color, failed endpoint verification, or Driver Station STOP.
 *
 * This is a one-ball PRACTICE template. The coordinates are a small open-floor
 * example, NOT a route through the BIOBUZZ field. No camera search, transfer,
 * firing, obstacle avoidance, or proof of a ball in the shooter is implemented.
 * Do not enable hardware until strafe, main IMU signs, RR tuning, intake and
 * color thresholds are verified and the route/clearance have been measured.
 * Does not depend on RobotTuningSupport or change MecanumDrive parameters.
 */
@Disabled // Collection preview for later; hardware stays blocked by its existing gates.
@Autonomous(name = "Robot - Collect and Stage (preview default)", group = "Preparation")
public class CollectAndStageAuto extends LinearOpMode {
    private static final boolean USE_HARDWARE = false;
    private static final boolean HARDWARE_AND_ROUTE_VERIFIED = false;
    private static final String INTAKE_NAME = "intake", COLOR_NAME = "colorSensor";
    private static final DcMotor.Direction INTAKE_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double INTAKE_POWER = 0.35;

    // EXAMPLE PRACTICE coordinates: robot CENTER, inches; X=initial forward,
    // Y=initial left; headings in radians, CCW positive. Replace all three poses.
    static final Pose2d START_POSE = new Pose2d(0, 0, 0);
    static final Pose2d PICKUP_ENTRY = new Pose2d(12, 0, 0);
    static final Pose2d PICKUP_END = new Pose2d(18, 0, 0);
    static final Pose2d STAGING_POSE = new Pose2d(6, 0, 0);
    private static final double TRANSIT_SPEED = 10, COLLECTION_SPEED = 5;
    private static final double AUTO_SECONDS = 28, MOVE_SECONDS = 8, COLLECT_SECONDS = 4;
    private static final double YELLOW_SECONDS = 0.12, CAPTURE_SECONDS = 0.35;
    private static final double POSITION_TOLERANCE_IN = 1.0;
    private static final double HEADING_TOLERANCE_RAD = Math.toRadians(4);
    private static final double SETTLE_SECONDS = 0.25, SETTLE_LIMIT_SECONDS = 0.75;
    // Robot-center bounds for this EXAMPLE practice space; not field obstacles.
    private static final double MIN_X = -6, MAX_X = 48, MIN_Y = -24, MAX_Y = 24;
    private static final double HUE_MIN = 35, HUE_MAX = 75, SAT_MIN = 0.40;
    private static final double NORMALIZED_VALUE_MIN = 0.008, RAW_VALUE_MIN = 20;

    enum Scenario { BALL_FOUND, NO_BALL, DRIVE_TIMEOUT }
    enum Phase { TO_PICKUP, COLLECT, CAPTURE, TO_STAGE, DONE, ABORTED }

    @Override public void runOpMode() throws InterruptedException {
        RobotIO io = null;
        try {
            if (!validPose(START_POSE) || !validPose(PICKUP_ENTRY)
                    || !validPose(PICKUP_END) || !validPose(STAGING_POSE)) {
                blocked("A configured practice pose is invalid or outside the robot-center bounds.");
                return;
            }
            if (hardwareMode() && !HARDWARE_AND_ROUTE_VERIFIED) {
                blocked("Hardware mode blocked: finish drive/intake/color calibration and measure the route first.");
                return;
            }
            Scenario scenario = Scenario.BALL_FOUND;
            if (hardwareMode()) {
                String problem = tuningProblem();
                if (problem != null) { blocked(problem); return; }
                HardwareIO real = new HardwareIO();
                io = real; // Assign before initialization so partial setup can still be stopped.
                real.initialize();
            } else io = new PreviewIO(scenario);

            boolean oldLeft = false, oldRight = false;
            telemetry.setMsTransmissionInterval(100);
            while (opModeInInit()) {
                if (!hardwareMode()) {
                    if (gamepad1.dpad_left && !oldLeft)
                        scenario = Scenario.values()[(scenario.ordinal() + 2) % 3];
                    if (gamepad1.dpad_right && !oldRight)
                        scenario = Scenario.values()[(scenario.ordinal() + 1) % 3];
                    ((PreviewIO) io).scenario = scenario;
                }
                oldLeft = gamepad1.dpad_left; oldRight = gamepad1.dpad_right;
                io.service(now());
                telemetry.addLine(hardwareMode() ? "HARDWARE: START runs the measured route. Clear intake first."
                        : "PREVIEW: no robot hardware is mapped or commanded.");
                telemetry.addData("Preview scenario (D-pad LEFT/RIGHT)", scenario);
                telemetry.addLine("Approach -> intake pass -> yellow confirmation -> capture -> stage -> stop.");
                showPoses(); telemetry.update(); sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;
            double began = now();
            io.service(began);
            io.resetStart();
            Mission mission = new Mission(io, began);
            while (opModeIsActive() && !mission.terminal()) {
                double t = now();
                io.service(t);
                mission.tick(t);
                showMission(mission, io, t - began);
                sleep(15);
            }
            io.stopAll();
            // Results remain visible. Completion and faults do not restart automatically.
            while (opModeIsActive()) {
                showMission(mission, io, now() - began); sleep(100);
            }
        } catch (RuntimeException e) {
            if (io != null) io.stopAll();
            blocked("Stopped: " + e.toString());
        } finally {
            if (io != null) io.stopAll();
            if (io instanceof HardwareIO) ((HardwareIO) io).closeSensor();
        }
    }

    private void blocked(String reason) throws InterruptedException {
        while (!isStopRequested()) {
            telemetry.addData("NOT RUNNING", reason); telemetry.update(); sleep(100);
        }
    }
    private void showPoses() {
        telemetry.addData("Practice poses (X/Y/deg)", "entry %.1f/%.1f/%.0f, end %.1f/%.1f/%.0f, stage %.1f/%.1f/%.0f",
                PICKUP_ENTRY.position.x, PICKUP_ENTRY.position.y, Math.toDegrees(PICKUP_ENTRY.heading.toDouble()),
                PICKUP_END.position.x, PICKUP_END.position.y, Math.toDegrees(PICKUP_END.heading.toDouble()),
                STAGING_POSE.position.x, STAGING_POSE.position.y, Math.toDegrees(STAGING_POSE.heading.toDouble()));
    }
    private void showMission(Mission m, RobotIO io, double seconds) {
        telemetry.addData("Mode", hardwareMode() ? "HARDWARE" : "SIMULATED PREVIEW");
        telemetry.addData("Phase / elapsed", "%s / %.1f s", m.phase, seconds);
        telemetry.addData("Result", m.message);
        Pose2d p = io.pose();
        telemetry.addData("Pose X/Y/deg", "%.2f / %.2f / %.1f", p.position.x, p.position.y,
                Math.toDegrees(p.heading.toDouble()));
        telemetry.addData("Yellow at intake / latched detection", "%s / %s", io.yellow(), m.ballSeen);
        telemetry.addLine("Stops at staging. Loading and firing need the confirmed mechanism hardware.");
        telemetry.update();
    }

    interface RobotIO {
        void service(double now);
        void resetStart();
        Pose2d pose();
        boolean yellow();
        String fault();
        void beginDrive(Pose2d goal, double speed, double now);
        boolean driveFinished();
        void stopDrive();
        void intake(double power);
        void stopAll();
    }

    /** Cooperative state machine. Both preview and hardware call these decisions. */
    static final class Mission {
        final RobotIO io;
        final double started;
        double phaseStarted, yellowSince = Double.NaN, finishedAt = Double.NaN;
        Phase phase = Phase.TO_PICKUP;
        String message = "Moving to pickup entry";
        boolean ballSeen;
        Mission(RobotIO io, double now) {
            this.io = io; started = phaseStarted = now;
            io.stopAll();
            if (!Double.isFinite(now) || !validPose(io.pose())) abort("Invalid start time or pose");
            else if (io.fault() != null) abort(io.fault());
            else if (io.yellow()) abort("Intake already sees yellow: clear it before starting");
            else io.beginDrive(PICKUP_ENTRY, TRANSIT_SPEED, now);
        }
        boolean terminal() { return phase == Phase.DONE || phase == Phase.ABORTED; }
        void tick(double now) {
            if (terminal()) return;
            if (!Double.isFinite(now) || now < phaseStarted) { abort("Invalid mission clock"); return; }
            if (now - started >= AUTO_SECONDS) { abort("Autonomous time limit"); return; }
            if (io.fault() != null) { abort(io.fault()); return; }
            if (!validPose(io.pose())) { abort("Pose invalid or outside configured practice bounds"); return; }
            if (!io.yellow()) yellowSince = Double.NaN;
            else if (!Double.isFinite(yellowSince)) yellowSince = now;
            switch (phase) {
                case TO_PICKUP:
                    if (now - phaseStarted >= MOVE_SECONDS) { abort("Pickup approach timed out"); break; }
                    if (arrived(PICKUP_ENTRY, now)) {
                        io.intake(INTAKE_POWER);
                        enter(Phase.COLLECT, now, "Slow intake pass; waiting for stable yellow");
                        yellowSince = Double.NaN;
                        io.beginDrive(PICKUP_END, COLLECTION_SPEED, now);
                    }
                    break;
                case COLLECT:
                    if (now - phaseStarted >= COLLECT_SECONDS) {
                        abort("No stable yellow detection before collection timeout"); break;
                    }
                    if (Double.isFinite(yellowSince) && now - yellowSince >= YELLOW_SECONDS) {
                        ballSeen = true; io.stopDrive();
                        enter(Phase.CAPTURE, now, "Yellow seen at intake; finishing short capture");
                    }
                    // At the end of the pass the robot waits stationary, with intake on,
                    // until a detection arrives or the same collection deadline expires.
                    break;
                case CAPTURE:
                    if (now - phaseStarted >= CAPTURE_SECONDS) {
                        io.intake(0);
                        enter(Phase.TO_STAGE, now, "Driving to staging; chamber loading is unverified");
                        io.beginDrive(STAGING_POSE, TRANSIT_SPEED, now);
                    }
                    break;
                case TO_STAGE:
                    if (now - phaseStarted >= MOVE_SECONDS) { abort("Staging drive timed out"); break; }
                    if (arrived(STAGING_POSE, now)) {
                        io.stopAll();
                        enter(Phase.DONE, now, "At staging; intake detection recorded. Loading/firing pending.");
                    }
                    break;
                default: break;
            }
        }
        private boolean arrived(Pose2d goal, double now) {
            if (!io.driveFinished()) return false;
            if (!Double.isFinite(finishedAt)) finishedAt = now;
            if (now - finishedAt < SETTLE_SECONDS) return false;
            if (near(io.pose(), goal)) return true;
            if (now - finishedAt >= SETTLE_LIMIT_SECONDS) abort("Path ended outside position/heading tolerance");
            return false;
        }
        private void enter(Phase next, double now, String result) {
            phase = next; phaseStarted = now; finishedAt = Double.NaN; message = result;
        }
        void abort(String reason) { phase = Phase.ABORTED; message = reason; io.stopAll(); }
    }

    private final class HardwareIO implements RobotIO {
        private final DcMotorEx[] driveMotors = new DcMotorEx[4];
        private MecanumDrive drive;
        private DcMotor intakeMotor;
        private ColorSensor raw;
        private NormalizedColorSensor normalized;
        private Action action;
        private boolean complete, colorYellow, ledOn;
        private String problem;
        void initialize() {
            // Physical FL, BL, FR, BR; retain the current Hub configuration names.
            String[] names = {"frontRight", "backRight", "backLeft", "frontLeft"};
            for (int i = 0; i < 4; i++) {
                driveMotors[i] = hardwareMap.get(DcMotorEx.class, names[i]);
                driveMotors[i].setPower(0);
            }
            intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_NAME);
            intakeMotor.setPower(0); intakeMotor.setDirection(INTAKE_DIRECTION);
            intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            raw = hardwareMap.tryGet(ColorSensor.class, COLOR_NAME);
            normalized = hardwareMap.tryGet(NormalizedColorSensor.class, COLOR_NAME);
            if (raw == null && normalized == null) throw new IllegalStateException("Missing colorSensor");
            if (raw != null) {
                try { raw.enableLed(true); ledOn = true; } catch (UnsupportedOperationException ignored) { }
            }
            drive = new MecanumDrive(hardwareMap, START_POSE);
        }
        @Override public void service(double now) {
            if (action != null) {
                if (!action.run(new TelemetryPacket())) {
                    action = null; complete = true; stopMotors(); drive.updatePoseEstimate();
                }
            } else drive.updatePoseEstimate();
            double r, g, b;
            if (normalized != null) {
                NormalizedRGBA c = normalized.getNormalizedColors(); r = c.red; g = c.green; b = c.blue;
            } else { r = raw.red(); g = raw.green(); b = raw.blue(); }
            double[] hsv = toHsv(r, g, b);
            if (!Double.isFinite(hsv[0])) problem = "Invalid color sensor values";
            colorYellow = yellowHsv(hsv, normalized != null ? NORMALIZED_VALUE_MIN : RAW_VALUE_MIN);
        }
        @Override public Pose2d pose() { return drive.localizer.getPose(); }
        @Override public void resetStart() { drive.localizer.setPose(START_POSE); }
        @Override public boolean yellow() { return colorYellow; }
        @Override public String fault() { return problem; }
        @Override public void beginDrive(Pose2d goal, double speed, double now) {
            stopDrive(); complete = false;
            Pose2d from = pose();
            if (nearExact(from, goal)) { complete = true; return; }
            if (distance(from, goal) < 0.01) {
                action = drive.actionBuilder(from).turnTo(goal.heading.toDouble()).build();
            } else {
                action = drive.actionBuilder(from).strafeToLinearHeading(goal.position, goal.heading.toDouble(),
                        new MinVelConstraint(Arrays.asList(drive.defaultVelConstraint,
                                new TranslationalVelConstraint(speed)))).build();
            }
        }
        @Override public boolean driveFinished() { return complete; }
        @Override public void stopDrive() { action = null; complete = false; stopMotors(); }
        @Override public void intake(double power) { if (intakeMotor != null) intakeMotor.setPower(power); }
        private void stopMotors() {
            for (DcMotorEx motor : driveMotors) if (motor != null) {
                try { motor.setPower(0); } catch (RuntimeException ignored) { }
            }
        }
        @Override public void stopAll() {
            stopDrive();
            if (intakeMotor != null) {
                try { intakeMotor.setPower(0); } catch (RuntimeException ignored) { }
            }
        }
        void closeSensor() {
            if (ledOn && raw != null) {
                try { raw.enableLed(false); } catch (RuntimeException ignored) { }
            }
        }
    }

    /** Deliberately simple preview: state decisions are tested, robot physics are not. */
    static final class PreviewIO implements RobotIO {
        Scenario scenario;
        Pose2d current = START_POSE, from = START_POSE, target = START_POSE;
        double clock, driveBegan, duration, intakeBegan, intakePower;
        boolean active, complete;
        int driveNumber;
        PreviewIO(Scenario scenario) { this.scenario = scenario; }
        @Override public void service(double now) {
            clock = now;
            if (active && !(scenario == Scenario.DRIVE_TIMEOUT && driveNumber == 1)) {
                double fraction = Math.max(0, Math.min(1, (now - driveBegan) / duration));
                current = new Pose2d(from.position.x + (target.position.x - from.position.x) * fraction,
                        from.position.y + (target.position.y - from.position.y) * fraction,
                        from.heading.toDouble() + angleError(target.heading.toDouble(), from.heading.toDouble()) * fraction);
                if (fraction >= 1) { active = false; complete = true; }
            }
        }
        @Override public Pose2d pose() { return current; }
        @Override public void resetStart() {
            stopAll(); current = START_POSE; driveNumber = 0;
        }
        @Override public boolean yellow() {
            return scenario == Scenario.BALL_FOUND && intakePower > 0 && clock - intakeBegan >= 0.60;
        }
        @Override public String fault() { return null; }
        @Override public void beginDrive(Pose2d goal, double speed, double now) {
            from = current; target = goal; driveBegan = now; driveNumber++;
            duration = Math.max(0.7, distance(from, goal) / speed + 0.4);
            active = true; complete = false;
        }
        @Override public boolean driveFinished() { return complete; }
        @Override public void stopDrive() { active = false; complete = false; }
        @Override public void intake(double power) {
            if (intakePower == 0 && power > 0) intakeBegan = clock;
            intakePower = power;
        }
        @Override public void stopAll() { stopDrive(); intake(0); }
    }

    static double now() { return System.nanoTime() * 1e-9; }
    private static boolean hardwareMode() { return USE_HARDWARE; }
    static double distance(Pose2d a, Pose2d b) {
        return Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    }
    static double angleError(double target, double current) {
        return Math.atan2(Math.sin(target - current), Math.cos(target - current));
    }
    static boolean near(Pose2d a, Pose2d b) {
        return distance(a, b) <= POSITION_TOLERANCE_IN
                && Math.abs(angleError(a.heading.toDouble(), b.heading.toDouble())) <= HEADING_TOLERANCE_RAD;
    }
    private static boolean nearExact(Pose2d a, Pose2d b) {
        return distance(a, b) < 0.01 && Math.abs(angleError(a.heading.toDouble(), b.heading.toDouble())) < 1e-4;
    }
    static boolean validPose(Pose2d p) {
        return p != null && Double.isFinite(p.position.x) && Double.isFinite(p.position.y)
                && Double.isFinite(p.heading.toDouble()) && p.position.x >= MIN_X && p.position.x <= MAX_X
                && p.position.y >= MIN_Y && p.position.y <= MAX_Y;
    }
    static String tuningProblem() {
        MecanumDrive.Params p = MecanumDrive.PARAMS;
        double[] positive = {p.inPerTick, p.lateralInPerTick, p.trackWidthTicks, p.kV,
                p.maxWheelVel, p.maxProfileAccel, -p.minProfileAccel, p.maxAngVel, p.maxAngAccel,
                p.axialGain, p.lateralGain, p.headingGain};
        for (double v : positive) if (!Double.isFinite(v) || v <= 0)
            return "MecanumDrive still has missing/invalid scale, feedforward, profile or position gains";
        double[] nonnegative = {p.kS, p.kA, p.axialVelGain, p.lateralVelGain, p.headingVelGain};
        for (double v : nonnegative) if (!Double.isFinite(v) || v < 0)
            return "MecanumDrive has invalid feedforward or velocity gains";
        return null;
    }
    static double[] toHsv(double r, double g, double b) {
        if (!Double.isFinite(r) || !Double.isFinite(g) || !Double.isFinite(b) || r < 0 || g < 0 || b < 0)
            return new double[] {Double.NaN, Double.NaN, Double.NaN};
        double high = Math.max(r, Math.max(g, b)), low = Math.min(r, Math.min(g, b));
        double d = high - low, h = 0;
        if (d > 0) {
            if (high == r) h = 60 * (((g - b) / d) % 6);
            else if (high == g) h = 60 * ((b - r) / d + 2);
            else h = 60 * ((r - g) / d + 4);
            if (h < 0) h += 360;
        }
        return new double[] {h, high == 0 ? 0 : d / high, high};
    }
    static boolean yellowHsv(double[] hsv, double minimum) {
        return Double.isFinite(hsv[0]) && Double.isFinite(hsv[1]) && Double.isFinite(hsv[2])
                && hsv[0] >= HUE_MIN && hsv[0] <= HUE_MAX && hsv[1] >= SAT_MIN && hsv[2] >= minimum;
    }
}
