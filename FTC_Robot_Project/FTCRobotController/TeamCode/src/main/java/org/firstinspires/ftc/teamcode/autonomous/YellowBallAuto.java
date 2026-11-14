package org.firstinspires.ftc.teamcode.autonomous;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import org.firstinspires.ftc.teamcode.MecanumDrive;

import android.graphics.Canvas;
import android.util.Size;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.telemetry.TelemetryPacket;
import com.acmerobotics.roadrunner.Action;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.ColorSensor;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.NormalizedColorSensor;
import com.qualcomm.robotcore.hardware.NormalizedRGBA;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.camera.calibration.CameraCalibration;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.VisionProcessor;
import org.firstinspires.ftc.vision.opencv.ColorBlobLocatorProcessor;
import org.firstinspires.ftc.vision.opencv.ColorRange;
import org.firstinspires.ftc.vision.opencv.ImageRegion;
import org.opencv.core.Mat;
import org.opencv.core.RotatedRect;

import java.util.ArrayList;
import java.util.Arrays;

/**
 * ROAD RUNNER 1.0.x + FTC SDK 12.0.0 quickstart API.
 * Requires the quickstart MecanumDrive, Localizer, tuning and messages files.
 * Read docs/YellowBallAuto_SETUP.md before enabling movement.
 *
 * This file contains the mission and its helper Actions as nested classes.
 * Your tuned Road Runner MecanumDrive is a separate, required helper class.
 * In that class, map frontLeft/backLeft/frontRight/backRight and imu. Select
 * DriveLocalizer for four connected drive-motor encoders, or select
 * TwoDeadWheelLocalizer after installing/wiring two perpendicular odometry pods.
 * This file does not initialize a second IMU or reset your pod encoders.
 *
 * NO CAMERA: drive a planned search route and creep straight at each station.
 * A color sensor sees objects at its mouth; it cannot locate distant balls.
 * WITH CAMERA: USE_WEBCAM=true adds yellow-blob steering near each station.
 * A yellow blob is a candidate, not proof that an object is a ball.
 * The close color sensor must confirm yellow before the intake runs.
 *
 * Finishes with the ball held at SHOOT_POSE. Does not fire a shooter.
 * Loader motion is a timed transfer with throat-clear confirmation. Without a
 * downstream sensor it cannot verify the final storage/shooter chamber.
 */
@Disabled // Later collection prototype; sensor-only defaults and configuration gates remain.
@Autonomous(name = "Robot - Yellow Ball Road Runner", group = "Team")
public class YellowBallAuto extends LinearOpMode {
    // FIRST RUN: color/camera telemetry only; no drive, intake, or servo mapping.
    private static final boolean SENSOR_CHECK_ONLY = true;
    private static final boolean ROBOT_CONFIGURED = false;
    private static final boolean USE_WEBCAM = false;

    // Based on the upside-down, outward-facing Hub on the robot's right side.
    // Verify this photo-based interpretation with RobotImuCheck before driving.
    private static final RevHubOrientationOnRobot.LogoFacingDirection HUB_LOGO_DIRECTION =
            RevHubOrientationOnRobot.LogoFacingDirection.RIGHT;
    private static final RevHubOrientationOnRobot.UsbFacingDirection HUB_USB_DIRECTION =
            RevHubOrientationOnRobot.UsbFacingDirection.DOWN;

    private static final String COLOR_NAME = "colorSensor";
    private static final String INTAKE_NAME = "intake";
    private static final String LOADER_NAME = "loader";      // YOUR configured name
    private static final String WEBCAM_NAME = "Webcam 1";
    private enum LoaderType { SERVO, MOTOR }
    private static final LoaderType LOADER_TYPE = LoaderType.SERVO;
    private static final DcMotor.Direction INTAKE_DIRECTION = DcMotor.Direction.FORWARD;
    private static final DcMotor.Direction LOADER_DIRECTION = DcMotor.Direction.FORWARD;
    private static final double INTAKE_POWER = 0.65;
    private static final double LOADER_POWER = 0.40;
    private static final double LOADER_HOLD_POSITION = 0.25; // EXAMPLE: measure yours
    private static final double LOADER_TRANSFER_POSITION = 0.70; // EXAMPLE
    private static final double MIN_LOAD_SECONDS = 0.55;
    private static final double LOAD_TIMEOUT_SECONDS = 2.0;
    private static final int TARGET_BALLS = 1; // Raise only for a tested magazine.

    // EXAMPLE robot-center coordinates, inches. X=initial forward, Y=initial left.
    // Heading is in radians, counterclockwise positive. Measure your own route.
    private static final Pose2d START_POSE = new Pose2d(0, 0, 0);
    private static final Pose2d[] SEARCH_STATIONS = {
            new Pose2d(18, 0, 0),
            new Pose2d(18, 12, 0),
            new Pose2d(18, -12, 0)
    };
    private static final Pose2d[] SHOOT_TRANSIT_WAYPOINTS = {
            new Pose2d(12, 0, 0)
    };
    private static final Pose2d SHOOT_POSE = new Pose2d(6, 0, Math.toRadians(90));
    // Allowed robot-center rectangle in the SAME coordinate frame. Include a
    // robot-footprint margin. This is a boundary check, not obstacle avoidance.
    private static final double MIN_X = -6, MAX_X = 54, MIN_Y = -30, MAX_Y = 30;
    private static final double ROUTE_SPEED_IN_S = 12;
    private static final double MOVE_TIMEOUT_SECONDS = 8;
    private static final double END_POSITION_TOLERANCE_IN = 2;
    private static final double END_HEADING_TOLERANCE_RAD = Math.toRadians(5);
    private static final double AUTO_LIMIT_SECONDS = 28;
    private static final double COLLECTION_CUTOFF_SECONDS = 17;

    // Yellow thresholds are STARTING VALUES. Calibrate with your actual ball,
    // empty intake and lighting in SENSOR_CHECK_ONLY mode.
    private static final double MIN_HUE = 35, MAX_HUE = 75; // degrees
    private static final double MIN_SATURATION = 0.40;
    private static final double MIN_NORMALIZED_VALUE = 0.008;
    private static final double MIN_RAW_VALUE = 20;
    private static final double COLOR_STABLE_SECONDS = 0.12;
    private static final double COLOR_CLEAR_SECONDS = 0.15;
    private static final double MAX_COLOR_DISTANCE_CM = 5;

    private static final double ACQUIRE_TIMEOUT_SECONDS = 4;
    private static final double MAX_ACQUIRE_TRAVEL_IN = 16;
    private static final double MAX_ACQUIRE_TURN_RAD = Math.toRadians(65);
    private static final double CREEP_POWER = 0.14;
    private static final double MAX_STEER_POWER = 0.20;
    private static final double CAMERA_TURN_KP = 0.40;
    private static final double HEADING_KP = 0.65;
    private static final double CAMERA_AIM_X_FRACTION = 0.50; // align to intake
    private static final double CAMERA_MAX_AGE_SECONDS = 0.25;
    private static final double CAMERA_READY_TIMEOUT_SECONDS = 3;
    private static final double HANDOFF_SECONDS = 0.40;
    private static final double HANDOFF_TRAVEL_IN = 3;
    private static final int CAMERA_WIDTH = 320, CAMERA_HEIGHT = 240;
    private static final int MIN_BLOB_AREA = 80, MAX_BLOB_AREA = 65000;

    private MecanumDrive drive;
    private DcMotor intakeMotor, loaderMotor;
    private Servo loaderServo;
    private ColorSensor colorSensor;
    private VisionPortal visionPortal;
    private TimedYellowProcessor cameraProcessor;
    private ColorReading color;
    private final StableSignal yellowSignal = new StableSignal();
    private double missionStarted;
    private String status = "Initializing";

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            colorSensor = hardwareMap.get(ColorSensor.class, COLOR_NAME);
            colorSensor.enableLed(true);
            if (USE_WEBCAM) initializeCamera();
            telemetry.setMsTransmissionInterval(100);

            if (SENSOR_CHECK_ONLY || !ROBOT_CONFIGURED) {
                // Works before and after START. Only sensor LEDs/camera are on.
                while (!isStopRequested()) {
                    color = readColor();
                    status = SENSOR_CHECK_ONLY ? "SENSOR CHECK: no actuator motion"
                            : "Set ROBOT_CONFIGURED after completing setup";
                    showTelemetry(0, 0);
                    sleep(30);
                }
                return;
            }

            validateRoute();
            // Apply before Road Runner constructs its IMU/localizer.
            MecanumDrive.PARAMS.logoFacingDirection = HUB_LOGO_DIRECTION;
            MecanumDrive.PARAMS.usbFacingDirection = HUB_USB_DIRECTION;
            drive = new MecanumDrive(hardwareMap, START_POSE);
            initializeMechanisms();
            while (opModeInInit()) {
                drive.updatePoseEstimate();
                color = readColor();
                status = "Ready: confirm route and empty intake";
                showTelemetry(0, 0);
                sleep(30);
            }
            waitForStart();
            if (isStopRequested()) return;
            drive.localizer.setPose(START_POSE);
            drive.updatePoseEstimate();
            holdLoader();
            missionStarted = now();
            Mission mission = new Mission();

            // Cooperative Action runner: no blocking loops inside an Action.
            // The mission owns the drivetrain; mechanisms never write drive power.
            while (opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                color = readColor();
                yellowSignal.update(color.yellow, now());
                TelemetryPacket packet = new TelemetryPacket();
                boolean keepRunning = mission.run(packet);
                FtcDashboard.getInstance().sendTelemetryPacket(packet);
                showTelemetry(mission.ballsLoaded, mission.station);
                if (!keepRunning) break;
                sleep(15);
            }
            stopAll();
            while (opModeIsActive()) {
                showTelemetry(mission.ballsLoaded, mission.station);
                sleep(100);
            }
        } finally {
            stopAll();
            if (visionPortal != null) visionPortal.close();
        }
    }

    private void initializeMechanisms() {
        intakeMotor = hardwareMap.get(DcMotor.class, INTAKE_NAME);
        intakeMotor.setPower(0);
        intakeMotor.setDirection(INTAKE_DIRECTION);
        intakeMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        intakeMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        if (LOADER_TYPE == LoaderType.SERVO) {
            loaderServo = hardwareMap.get(Servo.class, LOADER_NAME);
            // Do not move an uncalibrated servo during INIT.
        } else {
            loaderMotor = hardwareMap.get(DcMotor.class, LOADER_NAME);
            loaderMotor.setPower(0);
            loaderMotor.setDirection(LOADER_DIRECTION);
            loaderMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            loaderMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        }
    }

    private void initializeCamera() {
        ColorBlobLocatorProcessor locator = new ColorBlobLocatorProcessor.Builder()
                .setTargetColorRange(ColorRange.YELLOW)
                .setContourMode(ColorBlobLocatorProcessor.ContourMode.EXTERNAL_ONLY)
                .setRoi(ImageRegion.asUnityCenterCoordinates(-1, 0.4, 1, -1))
                .setDrawContours(true)
                .setBlurSize(5)
                .build();
        cameraProcessor = new TimedYellowProcessor(locator);
        visionPortal = new VisionPortal.Builder()
                .setCamera(hardwareMap.get(WebcamName.class, WEBCAM_NAME))
                .setCameraResolution(new Size(CAMERA_WIDTH, CAMERA_HEIGHT))
                .addProcessor(cameraProcessor)
                .build();
    }

    private enum Phase { TRAVEL_TO_SEARCH, ACQUIRE, LOAD, TRAVEL_TO_SHOOT, DONE, FAULT }

    /** Coordinates Actions and builds every new path from the measured pose. */
    private final class Mission implements Action {
        Phase phase = Phase.TRAVEL_TO_SEARCH;
        int station, ballsLoaded, shootWaypoint;
        DriveTo travel;
        AcquireBall acquire;
        LoadBall load;

        @Override
        public boolean run(TelemetryPacket packet) {
            double elapsed = now() - missionStarted;
            if (!opModeIsActive() || elapsed >= AUTO_LIMIT_SECONDS) {
                return fault("Stopped or autonomous time limit reached");
            }
            if (phase == Phase.DONE || phase == Phase.FAULT) return false;
            if (!insideBounds(pose())) return fault("Outside configured route boundary");

            // Reserve time to carry already-loaded balls back to the shooting pose.
            if (elapsed >= COLLECTION_CUTOFF_SECONDS
                    && (phase == Phase.TRAVEL_TO_SEARCH || phase == Phase.ACQUIRE)) {
                if (ballsLoaded == 0) return fault("Collection time ended with no ball");
                beginReturn();
            }

            switch (phase) {
                case TRAVEL_TO_SEARCH:
                    status = "Travel to search station " + (station + 1);
                    if (travel == null) travel = new DriveTo(SEARCH_STATIONS[station]);
                    if (!travel.run(packet)) {
                        if (!travel.success) return fault(travel.reason);
                        travel = null;
                        acquire = new AcquireBall();
                        phase = Phase.ACQUIRE;
                    }
                    break;
                case ACQUIRE:
                    status = USE_WEBCAM ? "Find/approach yellow candidate" : "Planned intake search";
                    if (!acquire.run(packet)) {
                        if (acquire.success) {
                            load = new LoadBall();
                            phase = Phase.LOAD;
                        } else {
                            packet.put("searchResult", acquire.reason);
                            nextStationOrReturn();
                        }
                    }
                    break;
                case LOAD:
                    status = "Transfer yellow ball into loader";
                    if (!load.run(packet)) {
                        if (!load.success) return fault("Loader jam or transfer not confirmed");
                        ballsLoaded++;
                        nextStationOrReturn();
                    }
                    break;
                case TRAVEL_TO_SHOOT:
                    status = "Carry ball(s) to shooting position";
                    Pose2d target = shootWaypoint < SHOOT_TRANSIT_WAYPOINTS.length
                            ? SHOOT_TRANSIT_WAYPOINTS[shootWaypoint] : SHOOT_POSE;
                    if (travel == null) travel = new DriveTo(target);
                    if (!travel.run(packet)) {
                        if (!travel.success) return fault(travel.reason);
                        travel = null;
                        if (shootWaypoint++ >= SHOOT_TRANSIT_WAYPOINTS.length) {
                            phase = Phase.DONE;
                            status = "At shooting position; ball held; firing not enabled";
                            stopAll();
                            return false;
                        }
                    }
                    break;
                default:
                    return false;
            }
            packet.put("phase", phase.toString());
            packet.put("ballsLoaded", ballsLoaded);
            packet.put("missionSeconds", elapsed);
            return phase != Phase.FAULT;
        }

        private void nextStationOrReturn() {
            if (ballsLoaded >= TARGET_BALLS || ++station >= SEARCH_STATIONS.length
                    || now() - missionStarted >= COLLECTION_CUTOFF_SECONDS) {
                if (ballsLoaded > 0) beginReturn();
                else fault("Search finished; no yellow ball collected");
            } else {
                phase = Phase.TRAVEL_TO_SEARCH;
                travel = null;
            }
        }

        private void beginReturn() {
            stopAll(); // Cancels any unfinished path before building the return path.
            drive.updatePoseEstimate();
            phase = Phase.TRAVEL_TO_SHOOT;
            travel = null;
            shootWaypoint = 0;
        }

        private boolean fault(String reason) {
            phase = Phase.FAULT;
            status = reason;
            stopAll();
            return false;
        }
    }

    /** A Road Runner path with a deadline and measured endpoint verification. */
    private final class DriveTo implements Action {
        final Pose2d target;
        final Action path;
        final double started = now();
        boolean success, profileFinished;
        double finishedAt;
        String reason = "Road Runner movement failed";

        DriveTo(Pose2d target) {
            this.target = target;
            drive.updatePoseEstimate();
            Pose2d start = pose();
            if (distance(start, target) < 0.05) {
                path = Math.abs(angleError(target.heading.toDouble(), start.heading.toDouble())) < 0.001
                        ? null : drive.actionBuilder(start).turnTo(target.heading.toDouble()).build();
            } else {
                path = drive.actionBuilder(start).strafeToLinearHeading(
                        target.position, target.heading.toDouble(),
                        new MinVelConstraint(Arrays.asList(drive.defaultVelConstraint,
                                new TranslationalVelConstraint(ROUTE_SPEED_IN_S))))
                        .build();
            }
        }

        @Override
        public boolean run(TelemetryPacket packet) {
            if (now() - started > MOVE_TIMEOUT_SECONDS) {
                stopDrive();
                reason = "Road Runner movement timed out";
                return false;
            }
            if (!profileFinished) {
                if (path != null && path.run(packet)) return true;
                profileFinished = true;
                finishedAt = now();
                stopDrive();
            }
            drive.updatePoseEstimate();
            if (now() - finishedAt < 0.15) return true;
            success = distance(pose(), target) <= END_POSITION_TOLERANCE_IN
                    && Math.abs(angleError(target.heading.toDouble(), pose().heading.toDouble()))
                    <= END_HEADING_TOLERANCE_RAD;
            reason = "Path ended outside position/heading tolerance; check Road Runner tuning";
            return false;
        }
    }

    /** Camera steering or a short straight search, stopped by the close sensor. */
    private final class AcquireBall implements Action {
        final double started = now();
        final double startHeading = pose().heading.toDouble();
        Pose2d previousPose = pose();
        double travelIn, lastSeen = -1, travelAtLastSeen, lastError, lastImageY;
        boolean success;
        String reason = "No yellow ball found";

        @Override
        public boolean run(TelemetryPacket packet) {
            drive.updatePoseEstimate();
            travelIn += distance(previousPose, pose());
            previousPose = pose();
            if (yellowSignal.isOnFor(now(), COLOR_STABLE_SECONDS)) {
                stopDrive();
                success = true;
                return false;
            }
            double elapsed = now() - started;
            if (elapsed >= ACQUIRE_TIMEOUT_SECONDS || travelIn >= MAX_ACQUIRE_TRAVEL_IN
                    || !insideBounds(pose())
                    || Math.abs(angleError(pose().heading.toDouble(), startHeading)) > MAX_ACQUIRE_TURN_RAD) {
                stopDrive();
                return false;
            }
            // Color confirmation comes before motor intake. Prevents intentional
            // pickup of a nearby non-yellow object that merely occupies the mouth.
            double forward = CREEP_POWER;
            double turn = clip(HEADING_KP * angleError(startHeading, pose().heading.toDouble()),
                    -MAX_STEER_POWER, MAX_STEER_POWER);
            if (USE_WEBCAM) {
                if (!cameraFresh()) {
                    stopDrive();
                    if (elapsed > CAMERA_READY_TIMEOUT_SECONDS) {
                        reason = "Camera not streaming fresh frames";
                        return false;
                    }
                    return true;
                }
                BlobTarget blob = bestBlob();
                if (blob != null) {
                    lastError = (blob.x - CAMERA_WIDTH * CAMERA_AIM_X_FRACTION) / (CAMERA_WIDTH / 2.0);
                    lastImageY = blob.y / CAMERA_HEIGHT;
                    lastSeen = now();
                    travelAtLastSeen = travelIn;
                    turn = cameraTurn(lastError);
                    forward = CREEP_POWER * Math.max(0, 1 - 2 * Math.abs(lastError));
                    packet.put("yellowImageError", lastError);
                } else if (canHandoff(now(), lastSeen, lastImageY, lastError,
                        travelIn - travelAtLastSeen)) {
                    // Briefly bridge a ball leaving the bottom of the camera view.
                    forward = CREEP_POWER;
                    turn = 0;
                } else {
                    // No target: look left/right in place, never drive forward blind.
                    double scanHeading = startHeading + Math.toRadians(25) * Math.sin(elapsed * 1.8);
                    turn = clip(HEADING_KP * angleError(scanHeading, pose().heading.toDouble()),
                            -MAX_STEER_POWER, MAX_STEER_POWER);
                    forward = 0;
                }
            }
            setDrive(forward, 0, turn);
            packet.put("acquireTravelIn", travelIn);
            return true;
        }
    }

    /** Timed transfer plus a continuously clear throat; count only on success. */
    private final class LoadBall implements Action {
        final double started = now();
        boolean success;

        @Override
        public boolean run(TelemetryPacket packet) {
            stopDrive();
            drive.updatePoseEstimate();
            double elapsed = now() - started;
            if (elapsed > LOAD_TIMEOUT_SECONDS) {
                stopAll();
                return false;
            }
            intakeMotor.setPower(INTAKE_POWER);
            transferLoader();
            // A clear mouth means no nearby object, not merely 'not yellow'.
            if (elapsed >= MIN_LOAD_SECONDS && throatClearSignal.isOnFor(now(), COLOR_CLEAR_SECONDS)) {
                intakeMotor.setPower(0);
                holdLoader();
                success = true;
                return false;
            }
            packet.put("loadSeconds", elapsed);
            return true;
        }
    }

    private final StableSignal throatClearSignal = new StableSignal();

    private ColorReading readColor() {
        double r, g, b, minimum;
        if (colorSensor instanceof NormalizedColorSensor) {
            NormalizedRGBA rgb = ((NormalizedColorSensor) colorSensor).getNormalizedColors();
            r = rgb.red; g = rgb.green; b = rgb.blue;
            minimum = MIN_NORMALIZED_VALUE;
        } else {
            r = colorSensor.red(); g = colorSensor.green(); b = colorSensor.blue();
            minimum = MIN_RAW_VALUE;
        }
        double[] hsv = rgbToHsv(r, g, b);
        double cm = Double.NaN;
        boolean rangeAvailable = colorSensor instanceof DistanceSensor;
        if (rangeAvailable) cm = ((DistanceSensor) colorSensor).getDistance(DistanceUnit.CM);
        boolean near = !rangeAvailable || (Double.isFinite(cm) && cm >= 0 && cm <= MAX_COLOR_DISTANCE_CM);
        boolean yellow = near && isYellow(hsv[0], hsv[1], hsv[2], minimum);
        // Invalid distance is unknown, never a confirmation of successful loading.
        boolean clear = throatClear(rangeAvailable, cm, hsv[2], minimum);
        throatClearSignal.update(clear, now());
        return new ColorReading(hsv[0], hsv[1], hsv[2], cm, yellow, clear);
    }

    private static final class ColorReading {
        final double hue, saturation, value, cm;
        final boolean yellow, clear;
        ColorReading(double h, double s, double v, double cm, boolean yellow, boolean clear) {
            hue = h; saturation = s; value = v; this.cm = cm;
            this.yellow = yellow; this.clear = clear;
        }
    }

    /** Freshness wrapper: stale camera frames never keep forward power applied. */
    private static final class TimedYellowProcessor implements VisionProcessor {
        final ColorBlobLocatorProcessor locator;
        volatile long lastFrameNanos;
        TimedYellowProcessor(ColorBlobLocatorProcessor locator) { this.locator = locator; }
        @Override public void init(int width, int height, CameraCalibration calibration) {
            locator.init(width, height, calibration);
        }
        @Override public Object processFrame(Mat frame, long captureTimeNanos) {
            Object context = locator.processFrame(frame, captureTimeNanos);
            lastFrameNanos = System.nanoTime();
            return context;
        }
        @Override public void onDrawFrame(Canvas canvas, int width, int height,
                float scaleBitmap, float scaleDensity, Object context) {
            locator.onDrawFrame(canvas, width, height, scaleBitmap, scaleDensity, context);
        }
    }

    private static final class BlobTarget {
        final double x, y;
        BlobTarget(double x, double y) { this.x = x; this.y = y; }
    }

    private BlobTarget bestBlob() {
        if (!cameraFresh()) return null;
        ArrayList<ColorBlobLocatorProcessor.Blob> blobs =
                new ArrayList<>(cameraProcessor.locator.getBlobs());
        ColorBlobLocatorProcessor.Blob best = null;
        for (ColorBlobLocatorProcessor.Blob blob : blobs) {
            if (blob.getContourArea() < MIN_BLOB_AREA || blob.getContourArea() > MAX_BLOB_AREA
                    || blob.getDensity() < 0.65 || blob.getDensity() > 1.0
                    || blob.getAspectRatio() < 1.0 || blob.getAspectRatio() > 1.8) continue;
            if (best == null || blob.getContourArea() > best.getContourArea()) best = blob;
        }
        if (best == null) return null;
        RotatedRect box = best.getBoxFit();
        return new BlobTarget(box.center.x, box.center.y);
    }

    private boolean cameraFresh() {
        return cameraProcessor != null && visionPortal != null
                && frameFresh(cameraProcessor.lastFrameNanos, System.nanoTime(),
                        visionPortal.getCameraState() == VisionPortal.CameraState.STREAMING);
    }

    private void transferLoader() {
        if (loaderServo != null) loaderServo.setPosition(LOADER_TRANSFER_POSITION);
        if (loaderMotor != null) loaderMotor.setPower(LOADER_POWER);
    }
    private void holdLoader() {
        if (loaderServo != null) loaderServo.setPosition(LOADER_HOLD_POSITION);
        if (loaderMotor != null) loaderMotor.setPower(0);
    }
    private Pose2d pose() { return drive.localizer.getPose(); }
    private void setDrive(double forward, double left, double ccw) {
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(forward, left), ccw));
    }
    private void stopDrive() { if (drive != null) setDrive(0, 0, 0); }
    private void stopAll() {
        stopDrive();
        if (intakeMotor != null) intakeMotor.setPower(0);
        if (loaderMotor != null) loaderMotor.setPower(0);
        // Preserve the servo's last position; do not move it unexpectedly on STOP.
    }

    private void showTelemetry(int balls, int station) {
        telemetry.addData("Status", status);
        telemetry.addData("Ball count / target", "%d / %d", balls, TARGET_BALLS);
        telemetry.addData("Search station", station + 1);
        if (color != null) {
            telemetry.addData("Hue / saturation / value", "%.1f / %.3f / %.5f",
                    color.hue, color.saturation, color.value);
            telemetry.addData("Close color", "yellow=%s, throat clear=%s", color.yellow, color.clear);
            telemetry.addData("Color-sensor range cm", color.cm);
        }
        if (drive != null) telemetry.addData("Pose: X / Y / heading", "%.1f / %.1f / %.1f deg",
                pose().position.x, pose().position.y, Math.toDegrees(pose().heading.toDouble()));
        if (USE_WEBCAM) {
            telemetry.addData("Camera fresh", cameraFresh());
            BlobTarget blob = bestBlob();
            telemetry.addData("Yellow candidate", blob == null ? "none"
                    : String.format("x=%.0f, y=%.0f", blob.x, blob.y));
        }
        telemetry.update();
    }

    private void validateRoute() {
        if (TARGET_BALLS < 1 || SEARCH_STATIONS.length == 0) {
            throw new IllegalArgumentException("Set target capacity and search stations");
        }
        if (!insideBounds(START_POSE) || !insideBounds(SHOOT_POSE)) {
            throw new IllegalArgumentException("Start/shoot pose outside configured bounds");
        }
        for (Pose2d p : SEARCH_STATIONS) if (!insideBounds(p)) {
            throw new IllegalArgumentException("Search station outside configured bounds");
        }
        for (Pose2d p : SHOOT_TRANSIT_WAYPOINTS) if (!insideBounds(p)) {
            throw new IllegalArgumentException("Shoot transit waypoint outside configured bounds");
        }
    }

    static boolean insideBounds(Pose2d p) {
        return Double.isFinite(p.heading.toDouble()) && p.position.x >= MIN_X && p.position.x <= MAX_X
                && p.position.y >= MIN_Y && p.position.y <= MAX_Y;
    }
    static double distance(Pose2d a, Pose2d b) {
        return Math.hypot(a.position.x - b.position.x, a.position.y - b.position.y);
    }
    static double angleError(double target, double actual) {
        return Math.atan2(Math.sin(target - actual), Math.cos(target - actual));
    }
    static double clip(double x, double min, double max) { return Math.max(min, Math.min(max, x)); }
    static double cameraTurn(double imageError) {
        return clip(-CAMERA_TURN_KP * imageError, -MAX_STEER_POWER, MAX_STEER_POWER);
    }
    static boolean frameFresh(long lastFrame, long currentTime, boolean streaming) {
        return streaming && lastFrame != 0 && currentTime >= lastFrame
                && (currentTime - lastFrame) * 1e-9 <= CAMERA_MAX_AGE_SECONDS;
    }
    static boolean throatClear(boolean hasRange, double cm, double value, double minimum) {
        return hasRange ? Double.isFinite(cm) && cm > MAX_COLOR_DISTANCE_CM : value < minimum;
    }
    static boolean canHandoff(double time, double lastSeen, double imageY,
            double imageError, double traveledSinceSeen) {
        return lastSeen >= 0 && time >= lastSeen && time - lastSeen < HANDOFF_SECONDS
                && imageY > 0.72 && Math.abs(imageError) < 0.20
                && traveledSinceSeen < HANDOFF_TRAVEL_IN;
    }
    static boolean isYellow(double hue, double saturation, double value, double minValue) {
        return hue >= MIN_HUE && hue <= MAX_HUE && saturation >= MIN_SATURATION && value >= minValue;
    }
    static double[] rgbToHsv(double r, double g, double b) {
        double max = Math.max(r, Math.max(g, b)), min = Math.min(r, Math.min(g, b));
        double d = max - min, hue = 0;
        if (d > 0) {
            if (max == r) hue = 60 * (((g - b) / d) % 6);
            else if (max == g) hue = 60 * ((b - r) / d + 2);
            else hue = 60 * ((r - g) / d + 4);
        }
        if (hue < 0) hue += 360;
        return new double[] {hue, max > 0 ? d / max : 0, max};
    }
    static final class StableSignal {
        private boolean on;
        private double since;
        void update(boolean value, double time) {
            if (value && !on) since = time;
            on = value;
        }
        boolean isOnFor(double time, double seconds) { return on && time - since >= seconds; }
    }
    private static double now() { return System.nanoTime() * 1e-9; }
}
