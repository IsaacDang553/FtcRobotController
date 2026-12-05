package org.firstinspires.ftc.teamcode.advanced;

import android.util.Size;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import java.util.ArrayDeque;
import java.util.Deque;
import java.util.List;

/** Relative CELL tracking. Never uses the moving Hive's dummy global robotPose. */
final class HiveAim implements AutoCloseable {
    final boolean mountConfirmed = HiveAimSettings.MOUNT_CONFIRMED;
    final double cameraForward = HiveAimSettings.CAMERA_FORWARD;
    final double cameraLeft = HiveAimSettings.CAMERA_LEFT;
    final double cameraYaw = Math.toRadians(HiveAimSettings.CAMERA_YAW);
    final double cameraPitch = Math.toRadians(HiveAimSettings.CAMERA_PITCH);
    final double launcherForward = HiveAimSettings.LAUNCHER_FORWARD;
    final double launcherLeft = HiveAimSettings.LAUNCHER_LEFT;
    final double launcherYaw = Math.toRadians(HiveAimSettings.LAUNCHER_YAW);
    final double cameraUpFromLauncher = HiveShotSettings.CAMERA_UP_FROM_LAUNCHER;
    final double nominalHeight = HiveShotSettings.NOMINAL_TARGET_HEIGHT_INCHES;
    final double launcherHeight = HiveShotSettings.LAUNCHER_HEIGHT_INCHES;
    final double launchAngle = HiveShotSettings.LAUNCH_ANGLE_DEG;
    final double frameAgeLimit = HiveAimSettings.MAX_FRAME_AGE_SECONDS;
    final double targetSettle = HiveAimSettings.TARGET_SETTLE_SECONDS;
    final double stableDistance = HiveAimSettings.TARGET_STABILITY_INCHES;
    final double stableRoll = HiveAimSettings.TARGET_STABILITY_ROLL_DEG;
    final int minPercent = HiveAimSettings.MIN_CLUSTER_PERCENT;
    final double maxRoll = HiveAimSettings.MAX_CELL_ROLL_DEG;
    final double minRange = HiveAimSettings.MIN_RANGE;
    final double maxRange = HiveAimSettings.MAX_RANGE;
    final double aimTolerance = Math.toRadians(HiveAimSettings.AIM_TOLERANCE_DEG);
    final double aimSettle = HiveAimSettings.AIM_SETTLE_SECONDS;
    final double maxTurn = HiveAimSettings.MAX_AIM_POWER;
    final double minTurn = HiveAimSettings.MIN_AIM_POWER;
    final double kp = HiveAimSettings.AIM_KP;
    final double kd = HiveAimSettings.AIM_KD;
    final double maxShotTurn = Math.toRadians(HiveAimSettings.MAX_SHOT_TURN_DEG);
    private final Deque<TimedPose> history = new ArrayDeque<>();
    private AprilTagProcessor processor;
    private VisionPortal portal;
    private String cameraState = "No camera";
    private String observationState = "Searching";
    private boolean blue;
    private String cluster = "";
    private Vector2d point;
    private Vector2d anchor;
    private Vector2d widthAxis;
    private double heightDelta = Double.NaN;
    private double approach = Double.NaN;
    private double anchorRoll;
    private double anchorHeight = Double.NaN;
    private double targetSince = Double.NaN;
    private double alignedSince = Double.NaN;
    private long latestCapture;
    private int frames;
    private int percent;
    private boolean visible;
    private double rawError = Double.NaN;
    private double error = Double.NaN;
    private double range = Double.NaN;
    private double roll = Double.NaN;
    private double age = Double.POSITIVE_INFINITY;
    private boolean stable;
    private boolean aimed;
    private double turn;

    HiveAim(boolean blue) {
        this.blue = blue;
        validate();
    }

    static HiveAim open(HardwareMap map, boolean blue) {
        HiveAim aim = new HiveAim(blue);
        String name = HiveAimSettings.WEBCAM.trim();
        WebcamName camera = map.tryGet(WebcamName.class, name);
        if (camera == null) {
            aim.cameraState = "Missing " + name;
            return aim;
        }
        try {
            aim.processor = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getBioBuzzTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            aim.portal = new VisionPortal.Builder().setCamera(camera)
                    .setCameraResolution(new Size(HiveAimSettings.CAMERA_WIDTH, HiveAimSettings.CAMERA_HEIGHT))
                    .setStreamFormat(VisionPortal.StreamFormat.MJPEG)
                    .addProcessor(aim.processor).build();
            aim.cameraState = "Opening camera";
        } catch (RuntimeException failure) {
            aim.close();
            aim.processor = null;
            aim.cameraState = "Camera start failed: " + failure.getClass().getSimpleName();
        }
        return aim;
    }

    void selectAlliance(boolean blue) {
        if (this.blue != blue) {
            this.blue = blue;
            clear("Alliance changed");
        }
    }

    void sample(long now, Pose2d pose) {
        history.addLast(new TimedPose(now, pose));
        while (history.size() > 2 && now - history.peekFirst().time > 650_000_000L) history.removeFirst();
        if (processor != null) {
            try {
                VisionPortal.CameraState state = portal.getCameraState();
                cameraState = state.toString();
                if (state == VisionPortal.CameraState.STREAMING) acceptFrame(now, processor.getFreshDetections());
                else clear("Camera not streaming");
            } catch (RuntimeException failure) {
                cameraState = "Camera read failed";
                clear(cameraState);
            }
        }
        updateGeometry(now, pose);
    }

    /** Testable with SDK detections; null is no new frame, empty is a lost target. */
    void acceptFrame(long now, List<AprilTagDetection> detections) {
        if (detections == null) return;
        AprilTagClusterDetection selected = null;
        String reason = "No upright " + (blue ? "blue" : "red") + " CELL";
        for (AprilTagDetection det : detections) {
            if (!(det instanceof AprilTagClusterDetection)) continue;
            AprilTagClusterDetection c = (AprilTagClusterDetection) det;
            if (c.metadata == null || !matchesAlliance(c.metadata.name, blue) || c.ftcPose == null) continue;
            AprilTagPoseFtc p = c.ftcPose;
            if (c.distanceUnit != DistanceUnit.INCH || !finite(p.x, p.y, p.z, p.roll) || p.y <= 0) continue;
            if (Math.abs(p.roll) >= maxRoll) { reason = "CELL down or tipping"; continue; }
            if (c.percentClusterFound < minPercent) { reason = "Need more visible tags"; continue; }
            if (c.frameAcquisitionNanoTime <= 0 || c.frameAcquisitionNanoTime > now
                    || (now - c.frameAcquisitionNanoTime) * 1e-9 > frameAgeLimit) continue;
            if (selected == null || c.metadata.name.equals(cluster)
                    || !selected.metadata.name.equals(cluster) && c.percentClusterFound > selected.percentClusterFound)
                selected = c;
        }
        if (selected == null) { clear(reason); return; }
        long capture = selected.frameAcquisitionNanoTime;
        if (capture <= latestCapture) return; // duplicates never build target confidence
        Pose2d capturePose = poseAt(capture);
        if (capturePose == null) { clear("Waiting for capture-time odometry"); return; }
        Vector2d body = project(selected.ftcPose, cameraForward, cameraLeft, cameraYaw, cameraPitch);
        Vector2d exit = new Vector2d(launcherForward, launcherLeft);
        double observedRange = body.minus(exit).norm();
        if (!Double.isFinite(observedRange) || observedRange < minRange || observedRange > maxRange) {
            clear("Target outside tracking range"); return;
        }
        Vector2d observed = capturePose.position.plus(capturePose.heading.times(body));
        double up = selected.ftcPose.y * Math.sin(cameraPitch) + selected.ftcPose.z * Math.cos(cameraPitch);
        double observedHeight = Double.isFinite(cameraUpFromLauncher) ? up + cameraUpFromLauncher
                : Double.isFinite(launcherHeight) ? nominalHeight - launcherHeight : Double.NaN;
        double captureSeconds = capture * 1e-9;
        boolean switched = !selected.metadata.name.equals(cluster);
        if (anchor == null || switched || observed.minus(anchor).norm() > stableDistance
                || Double.isFinite(observedHeight) && Double.isFinite(anchorHeight) && Math.abs(observedHeight - anchorHeight) > stableDistance
                || Math.abs(wrapDegrees(selected.ftcPose.roll - anchorRoll)) > stableRoll
                || (capture - latestCapture) * 1e-9 > frameAgeLimit) {
            point = anchor = observed;
            anchorRoll = selected.ftcPose.roll;
            anchorHeight = heightDelta = observedHeight;
            targetSince = captureSeconds;
            frames = 1;
            alignedSince = Double.NaN;
        } else {
            point = point.plus(observed.minus(point).times(0.5));
            heightDelta = Double.isFinite(observedHeight) && Double.isFinite(heightDelta)
                    ? heightDelta + .5 * (observedHeight - heightDelta) : observedHeight;
            frames++;
        }
        cluster = selected.metadata.name;
        widthAxis = openingWidthAxis(selected, capturePose);
        roll = selected.ftcPose.roll;
        percent = selected.percentClusterFound;
        latestCapture = capture;
        visible = true;
        observationState = "Tracking";
    }

    void updateGeometry(long now, Pose2d pose) {
        age = latestCapture == 0 ? Double.POSITIVE_INFINITY : (now - latestCapture) * 1e-9;
        stable = visible && point != null && age >= 0 && age <= frameAgeLimit && frames >= 3
                && latestCapture * 1e-9 - targetSince >= targetSettle;
        if (point == null || !visible || age > frameAgeLimit || age < 0) {
            rawError = error = range = approach = Double.NaN;
            stable = aimed = false;
            turn = 0;
            alignedSince = Double.NaN;
            if (visible) observationState = "Target stale";
            return;
        }
        Vector2d exit = pose.position.plus(pose.heading.times(new Vector2d(launcherForward, launcherLeft)));
        Vector2d ray = point.minus(exit);
        range = ray.norm();
        rawError = wrap(Math.atan2(ray.y, ray.x) - pose.heading.toDouble() - launcherYaw);
        approach = widthAxis == null ? Double.NaN : Math.toDegrees(Math.asin(Math.max(-1, Math.min(1,
                (widthAxis.x * ray.x + widthAxis.y * ray.y) / range))));
        if (!Double.isFinite(range) || range < minRange || range > maxRange) stable = false;
    }

    void steer(double now, double yawRate, boolean requested, double trimDegrees) {
        steer(now, yawRate, requested, trimDegrees, Math.toDegrees(aimTolerance));
    }

    void steer(double now, double yawRate, boolean requested, double trimDegrees, double toleranceDegrees) {
        aimed = false;
        turn = 0;
        double tolerance = Math.min(aimTolerance, Math.toRadians(toleranceDegrees));
        error = wrap(rawError - Math.toRadians(trimDegrees));
        if (!mountConfirmed || !stable || !finite(error, yawRate, tolerance) || tolerance <= 0 || !requested) {
            alignedSince = Double.NaN;
            return;
        }
        if (Math.abs(error) <= tolerance && Math.abs(yawRate) <= maxShotTurn) {
            if (Double.isNaN(alignedSince)) alignedSince = now;
            aimed = now - alignedSince >= aimSettle;
        } else {
            alignedSince = Double.NaN;
            double output = kp * error - kd * yawRate;
            if (Math.abs(error) > tolerance && Math.abs(yawRate) < Math.toRadians(9)
                    && Math.abs(output) < minTurn) output = Math.copySign(minTurn, error);
            turn = Math.max(-maxTurn, Math.min(maxTurn, output));
        }
    }

    private void clear(String reason) {
        visible = stable = aimed = false;
        frames = 0;
        anchor = point = null;
        widthAxis = null;
        heightDelta = approach = Double.NaN;
        cluster = "";
        targetSince = alignedSince = Double.NaN;
        rawError = error = range = Double.NaN;
        turn = 0;
        observationState = reason;
    }

    private Pose2d poseAt(long time) {
        TimedPose previous = null;
        for (TimedPose sample : history) {
            if (sample.time == time) return sample.pose;
            if (sample.time > time) {
                if (previous == null) return null;
                double fraction = (double) (time - previous.time) / (sample.time - previous.time);
                return new Pose2d(previous.pose.position.plus(sample.pose.position.minus(previous.pose.position).times(fraction)),
                        previous.pose.heading.plus(sample.pose.heading.minus(previous.pose.heading) * fraction));
            }
            previous = sample;
        }
        return null;
    }

    static Vector2d project(AprilTagPoseFtc p, double cameraForward, double cameraLeft,
                            double cameraYaw, double cameraPitch) {
        double forward = p.y * Math.cos(cameraPitch) - p.z * Math.sin(cameraPitch);
        double left = -p.x;
        return new Vector2d(cameraForward + forward * Math.cos(cameraYaw) - left * Math.sin(cameraYaw),
                cameraLeft + forward * Math.sin(cameraYaw) + left * Math.cos(cameraYaw));
    }

    static boolean matchesAlliance(String name, boolean blue) {
        return (blue ? "BLUE SCORING" : "RED SCORING").equals(name)
                || (blue ? "BLUE AUDIENCE" : "RED AUDIENCE").equals(name);
    }

    String fingerprint() {
        return "v2|" + cameraForward + "|" + cameraLeft + "|" + cameraYaw + "|" + cameraPitch
                + "|" + launcherForward + "|" + launcherLeft + "|" + launcherYaw
                + "|" + HiveAimSettings.WEBCAM + "|" + HiveAimSettings.CAMERA_WIDTH + "|" + HiveAimSettings.CAMERA_HEIGHT
                + "|" + launchAngle + "|" + launcherHeight + "|" + nominalHeight + "|" + cameraUpFromLauncher;
    }

    private Vector2d openingWidthAxis(AprilTagClusterDetection c, Pose2d capturePose) {
        if (c.rawPose == null || c.rawPose.R == null) return null;
        try {
            double forward = c.rawPose.R.get(2, 0), left = -c.rawPose.R.get(0, 0), up = -c.rawPose.R.get(1, 0);
            if (!finite(forward, left, up)) return null;
            double f = forward * Math.cos(cameraPitch) - up * Math.sin(cameraPitch);
            Vector2d body = new Vector2d(f * Math.cos(cameraYaw) - left * Math.sin(cameraYaw),
                    f * Math.sin(cameraYaw) + left * Math.cos(cameraYaw));
            double length = body.norm();
            return length < 0.5 ? null : capturePose.heading.times(body.times(1 / length));
        } catch (RuntimeException invalidMatrix) { return null; }
    }

    private void validate() {
        if (!finite(cameraForward, cameraLeft, cameraYaw, cameraPitch, launcherForward, launcherLeft, launcherYaw,
                frameAgeLimit, targetSettle, stableDistance, stableRoll, maxRoll, minRange, maxRange,
                aimTolerance, aimSettle, maxTurn, minTurn, kp, kd, maxShotTurn)
                || Math.abs(cameraPitch) >= Math.PI / 2 || frameAgeLimit <= 0 || targetSettle < 0
                || stableDistance <= 0 || stableRoll <= 0 || minPercent < 25 || minPercent > 100
                || maxRoll <= 0 || maxRoll >= 90 || minRange <= 0 || maxRange <= minRange
                || aimTolerance <= 0 || aimSettle < 0 || maxTurn <= 0 || maxTurn > 1
                || minTurn < 0 || minTurn > maxTurn || kp <= 0 || kd < 0 || maxShotTurn <= 0
                || HiveAimSettings.CAMERA_WIDTH <= 0 || HiveAimSettings.CAMERA_HEIGHT <= 0)
            throw new IllegalArgumentException("Check HiveAimSettings geometry and limits");
    }

    static boolean finite(double... values) {
        for (double value : values) if (!Double.isFinite(value)) return false;
        return true;
    }
    static double wrap(double value) { return Math.atan2(Math.sin(value), Math.cos(value)); }
    static double wrapDegrees(double value) { return Math.toDegrees(wrap(Math.toRadians(value))); }
    boolean stable() { return stable; }
    boolean aimed() { return aimed; }
    double turn() { return turn; }
    double range() { return range; }
    double heightDelta() { return heightDelta; }
    double approachDegrees() { return approach; }
    double rawErrorDegrees() { return Math.toDegrees(rawError); }
    double errorDegrees() { return Math.toDegrees(error); }
    double ageSeconds() { return age; }
    double roll() { return roll; }
    int percent() { return percent; }
    String cluster() { return cluster; }
    String cameraState() { return cameraState; }
    String trackingState() { return stable ? "Stable" : processor == null && !visible ? cameraState : observationState; }

    @Override public void close() {
        if (portal != null) { portal.close(); portal = null; }
    }

    private static final class TimedPose {
        final long time;
        final Pose2d pose;
        TimedPose(long time, Pose2d pose) { this.time = time; this.pose = pose; }
    }
}
