package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import java.lang.ref.WeakReference;

/** One V5 drive/localizer per explicitly initialized Blocks OpMode. No worker thread. */
final class FieldOdometry {
    private static WeakReference<LinearOpMode> owner = new WeakReference<>(null);
    private static MecanumDrive drive;
    private static boolean initialized;
    private static boolean invalid;
    private static Pose2d declaredOrigin;

    private FieldOdometry() { }

    private static void bind(LinearOpMode active) {
        if (active == null || !active.opModeIsActive())
            throw new IllegalStateException("Call field odometry after START.");
        if (owner.get() != active) {
            owner = new WeakReference<>(active);
            drive = null;
            initialized = false;
            invalid = false;
            declaredOrigin = null;
        }
    }

    /** Preserve the tested V5 initialization, including legacy two-pod fallback. */
    static MecanumDrive create(LinearOpMode active, Pose2d origin) {
        MecanumDrive result = new MecanumDrive(active.hardwareMap, origin, true);
        if (result.localizer instanceof PinpointLocalizer) {
            ((PinpointLocalizer) result.localizer).useHubYaw(result.lazyImu.get(), origin);
        }
        return result;
    }

    static void initialize(LinearOpMode active, Pose2d pose) {
        bind(active);
        if (initialized) {
            require(active); // never silently recover an invalid field pose
            if (sameOrigin(declaredOrigin, pose)) return; // no reset, no lost displacement
            throw new IllegalStateException("Different field origin requested. Use resetPose at a known pose.");
        }
        Shake.stopFor(active);
        drive = create(active, pose);
        initialized = true;
        declaredOrigin = pose;
        invalid = false;
    }

    static boolean sameOrigin(Pose2d a, Pose2d b) {
        return a != null && b != null && Math.hypot(a.position.x-b.position.x,a.position.y-b.position.y)<=1e-9
                && Math.abs(Math.IEEEremainder(a.heading.toDouble()-b.heading.toDouble(),2*Math.PI))<=1e-9;
    }

    static boolean isInitialized(LinearOpMode active) {
        bind(active);
        return initialized;
    }

    static MecanumDrive require(LinearOpMode active) {
        bind(active);
        if (!initialized) throw new IllegalStateException("Call initializeOdometry first.");
        if (invalid || drive == null) throw new IllegalStateException("Field pose invalid. Use resetPose at a known pose.");
        return drive;
    }

    static Pose2d sample(LinearOpMode active) {
        MecanumDrive current = require(active);
        try {
            current.updatePoseEstimate();
            Pose2d pose = current.localizer.getPose();
            if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                    || !Double.isFinite(pose.heading.toDouble())) {
                throw new IllegalStateException("Nonfinite field pose.");
            }
            return pose;
        } catch (RuntimeException failure) {
            invalidate(active);
            throw failure;
        }
    }

    static void reset(LinearOpMode active, Pose2d pose) {
        bind(active);
        if (!initialized) { initialize(active, pose); return; }
        Shake.stopFor(active);
        // Rebuild only after an explicit, known-pose recovery from a fault.
        if (invalid || drive == null) {
            drive = create(active, pose);
        } else {
            try {
                sample(active); // fresh encoder and yaw baseline before setPose
                drive.localizer.setPose(pose);
            } catch (RuntimeException failure) {
                invalidate(active);
                throw failure;
            }
        }
        declaredOrigin = pose;
        invalid = false;
    }

    static void invalidate(LinearOpMode active) {
        if (owner.get() == active && initialized) invalid = true;
    }

    /** Relative commands without explicit initialization retain their original local origin. */
    static MecanumDrive forRelative(LinearOpMode active) {
        return isInitialized(active) ? require(active) : create(active, new Pose2d(0, 0, 0));
    }

    static Pose2d pose(double x, double y, double headingDegrees) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(headingDegrees))
            throw new IllegalArgumentException("Pose must contain finite numbers.");
        return new Pose2d(x, y, Math.toRadians(Math.IEEEremainder(headingDegrees, 360)));
    }
}
