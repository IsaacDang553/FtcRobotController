package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagLibrary;
import org.firstinspires.ftc.vision.apriltag.AprilTagPoseFtc;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;

import java.util.ArrayDeque;
import java.util.Deque;
import java.util.List;

/** Estimates a goal in odometry coordinates and re-aims from the current launcher location. */
final class AprilTagAim implements AutoCloseable {
    private static final long FRESH_NS = 240_000_000L;
    private static final long COAST_NS = 450_000_000L;
    private static final long AIM_SETTLE_NS = 200_000_000L;
    private static final double AIM_TOLERANCE = Math.toRadians(2);

    private final int tagId = AdvancedSettings.TAG_ID;
    private final double tagSize = AdvancedSettings.TAG_SIZE_INCHES;
    private final String cluster = AdvancedSettings.TAG_CLUSTER.trim();
    private final Vector2d cameraOffset =
            new Vector2d(AdvancedSettings.CAMERA_FORWARD, AdvancedSettings.CAMERA_LEFT);
    private final Rotation2d cameraYaw = Rotation2d.exp(Math.toRadians(AdvancedSettings.CAMERA_YAW));
    private final double cameraPitch = Math.toRadians(AdvancedSettings.CAMERA_PITCH);
    private final Vector2d launcherOffset =
            new Vector2d(AdvancedSettings.LAUNCHER_FORWARD, AdvancedSettings.LAUNCHER_LEFT);
    private final Rotation2d launcherYaw = Rotation2d.exp(Math.toRadians(AdvancedSettings.LAUNCHER_YAW));
    private final Vector2d goalOffset = AdvancedSettings.USE_MAPPED_GOAL
            ? new Vector2d(AdvancedSettings.MAPPED_GOAL_X - AdvancedSettings.REFERENCE_TAG_X,
                    AdvancedSettings.MAPPED_GOAL_Y - AdvancedSettings.REFERENCE_TAG_Y)
            : new Vector2d(AdvancedSettings.GOAL_FROM_TAG_X, AdvancedSettings.GOAL_FROM_TAG_Y);
    private final double maxTurn = AdvancedSettings.MAX_AIM_POWER;
    private final Deque<TimedPose> history = new ArrayDeque<>();

    private AprilTagProcessor processor;
    private VisionPortal portal;
    private String cameraStatus = "Opening camera";
    private Vector2d estimatedGoal;
    private long latestCapture;
    private int acceptedFrames;
    private boolean visible;
    private long alignedSince;
    private boolean aimed;
    private boolean canSteer;
    private double error = Double.NaN;
    private double range = Double.NaN;
    private double turn;
    private long age = Long.MAX_VALUE;

    static AprilTagAim open(HardwareMap hardwareMap) {
        AprilTagAim aim = new AprilTagAim();
        if (!aim.validMount()) {
            aim.cameraStatus = "Check aim settings";
            return aim;
        }
        String name = AdvancedSettings.WEBCAM.trim();
        WebcamName webcam = name.isEmpty() ? null : hardwareMap.tryGet(WebcamName.class, name);
        if (webcam == null) {
            aim.cameraStatus = "Webcam unavailable: " + name;
            return aim;
        }
        try {
            AprilTagProcessor.Builder builder = new AprilTagProcessor.Builder()
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES);
            if (aim.cluster.isEmpty() && aim.tagSize > 0) {
                builder.setTagLibrary(new AprilTagLibrary.Builder()
                        .addTag(aim.tagId, "Aim target", aim.tagSize, DistanceUnit.INCH).build());
            }
            aim.processor = builder.build();
            aim.portal = new VisionPortal.Builder().setCamera(webcam)
                    .addProcessor(aim.processor).build();
        } catch (RuntimeException failure) {
            aim.processor = null;
            aim.cameraStatus = "Webcam start failed: " + failure.getMessage();
        }
        return aim;
    }

    void update(long now, Pose2d pose, double yawRate, boolean requested) {
        history.addLast(new TimedPose(now, pose));
        while (history.size() > 1 && now - history.getFirst().time > 600_000_000L) {
            history.removeFirst();
        }
        readCamera(now);
        updateSteering(now, pose, yawRate, requested);
    }

    private void readCamera(long now) {
        if (processor == null) {
            return;
        }
        try {
            VisionPortal.CameraState state = portal.getCameraState();
            cameraStatus = state.toString();
            if (state != VisionPortal.CameraState.STREAMING) {
                visible = false;
                return;
            }
            acceptFrame(now, processor.getFreshDetections());
        } catch (RuntimeException failure) {
            visible = false;
            processor = null;
            cameraStatus = "Webcam read failed: " + failure.getMessage();
        }
    }

    /** Null means there is no new frame. An empty frame means the tag was lost. */
    void acceptFrame(long now, List<AprilTagDetection> detections) {
        if (detections == null) {
            return;
        }
        visible = false;
        for (AprilTagDetection detection : detections) {
            if (detection.ftcPose != null && matches(detection)
                    && observe(now, detection.frameAcquisitionNanoTime, detection.ftcPose)) {
                visible = true;
                return;
            }
        }
    }

    private boolean matches(AprilTagDetection detection) {
        if (cluster.isEmpty() && detection instanceof AprilTagSingleDetection) {
            AprilTagSingleDetection tag = (AprilTagSingleDetection) detection;
            return tag.id == tagId && tag.hamming == 0;
        }
        if (!cluster.isEmpty() && detection instanceof AprilTagClusterDetection) {
            AprilTagClusterDetection group = (AprilTagClusterDetection) detection;
            return group.metadata != null && cluster.equalsIgnoreCase(group.metadata.name);
        }
        return false;
    }

    private boolean observe(long now, long capture, AprilTagPoseFtc tag) {
        if (capture <= latestCapture || capture > now || now - capture > FRESH_NS
                || !Double.isFinite(tag.x) || !Double.isFinite(tag.y) || !Double.isFinite(tag.z)
                || tag.y <= 0 || !Double.isFinite(tag.range) || tag.range < 6 || tag.range > 120) {
            return false;
        }
        Pose2d capturePose = poseAt(capture);
        if (capturePose == null) {
            return false;
        }
        Vector2d observedGoal = projectTag(capturePose, cameraOffset, cameraYaw, cameraPitch, tag)
                .plus(goalOffset);
        if (estimatedGoal == null || capture - latestCapture > COAST_NS) {
            estimatedGoal = observedGoal;
            acceptedFrames = 1;
            alignedSince = 0;
        } else {
            Vector2d correction = observedGoal.minus(estimatedGoal);
            if (correction.norm() > Math.max(5, tag.range * 0.09)) {
                return false;
            }
            estimatedGoal = estimatedGoal.plus(correction.times(0.45));
            acceptedFrames = Math.min(2, acceptedFrames + 1);
        }
        latestCapture = capture;
        return true;
    }

    private void updateSteering(long now, Pose2d pose, double yawRate, boolean requested) {
        age = estimatedGoal == null ? Long.MAX_VALUE : now - latestCapture;
        turn = 0;
        aimed = false;
        canSteer = estimatedGoal != null && age <= COAST_NS && acceptedFrames >= 2;
        if (!canSteer) {
            error = range = Double.NaN;
            alignedSince = 0;
            return;
        }
        Vector2d exit = pose.position.plus(pose.heading.times(launcherOffset));
        Vector2d toGoal = estimatedGoal.minus(exit);
        range = toGoal.norm();
        if (range < 6) {
            error = Double.NaN;
            canSteer = false;
            alignedSince = 0;
            return;
        }
        error = toGoal.angleCast().minus(pose.heading.times(launcherYaw));
        if (requested) {
            turn = MotionFollower.turnPower(error, yawRate, maxTurn, AIM_TOLERANCE);
        }
        if (requested && visible && age <= FRESH_NS && Math.abs(error) <= AIM_TOLERANCE
                && Math.abs(yawRate) <= Math.toRadians(7)) {
            if (alignedSince == 0) {
                alignedSince = now;
            }
            aimed = now - alignedSince >= AIM_SETTLE_NS;
        } else {
            alignedSince = 0;
        }
    }

    private Pose2d poseAt(long time) {
        TimedPose previous = null;
        for (TimedPose sample : history) {
            if (sample.time == time) {
                return sample.pose;
            }
            if (sample.time > time) {
                if (previous == null) {
                    return null;
                }
                double fraction = (double) (time - previous.time) / (sample.time - previous.time);
                Vector2d position = previous.pose.position.plus(
                        sample.pose.position.minus(previous.pose.position).times(fraction));
                Rotation2d heading = previous.pose.heading.plus(
                        sample.pose.heading.minus(previous.pose.heading) * fraction);
                return new Pose2d(position, heading);
            }
            previous = sample;
        }
        return null;
    }

    static Vector2d projectTag(Pose2d pose, Vector2d cameraOffset, Rotation2d cameraYaw,
                               double cameraPitch, AprilTagPoseFtc tag) {
        double forward = tag.y * Math.cos(cameraPitch) - tag.z * Math.sin(cameraPitch);
        Vector2d fromCamera = cameraYaw.times(new Vector2d(forward, -tag.x));
        return pose.position.plus(pose.heading.times(cameraOffset.plus(fromCamera)));
    }

    boolean hasCamera() {
        return processor != null;
    }

    boolean canSteer() {
        return canSteer;
    }

    boolean aimed() {
        return aimed;
    }

    double turn() {
        return turn;
    }

    void show(Telemetry telemetry) {
        telemetry.addData("Camera / target", "%s / %s", cameraStatus, cluster.isEmpty() ? tagId : cluster);
        if (canSteer) {
            String state = visible && age <= FRESH_NS ? "Tracking" : "Coasting";
            telemetry.addData("Aim", "%s | %+.1f deg | %.1f in | %d ms",
                    aimed ? "AIMED" : state, Math.toDegrees(error), range, age / 1_000_000);
        } else {
            telemetry.addData("Aim", "Searching for selected tag");
        }
    }

    @Override
    public void close() {
        if (portal != null) {
            portal.close();
        }
    }

    private boolean validMount() {
        boolean validTarget = !cluster.isEmpty() || tagId >= 0 && tagSize >= 0 && Double.isFinite(tagSize);
        return validTarget && maxTurn > 0 && maxTurn <= 1
                && Double.isFinite(cameraOffset.norm()) && Double.isFinite(cameraYaw.toDouble())
                && Double.isFinite(cameraPitch) && Math.abs(cameraPitch) <= Math.PI / 2
                && Double.isFinite(launcherOffset.norm()) && Double.isFinite(launcherYaw.toDouble())
                && Double.isFinite(goalOffset.norm());
    }

    private static final class TimedPose {
        final long time;
        final Pose2d pose;

        TimedPose(long time, Pose2d pose) {
            this.time = time;
            this.pose = pose;
        }
    }
}
