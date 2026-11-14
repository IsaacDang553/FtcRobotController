package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Twist2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/** Road Runner pose from two tracking wheels and the Control Hub IMU. */
@Config
public final class TwoPodLocalizer implements Localizer {
    public static final class Params {
        public double forwardInchesPerTick = 24.0 / 12531.0;
        public double sidewaysInchesPerTick = 24.0 / 12619.0;
        public boolean reverseForward = true;
        public boolean reverseSideways = true;

        // Effective offsets in inches, fitted from centered left and right turns.
        // Positive offsets point left for the forward pod and forward for the sideways pod.
        public double forwardPodLeftOffset = -0.12;
        public double sidewaysPodForwardOffset = -3.43;
    }

    public static Params PARAMS = new Params();

    private static final PoseVelocity2d STATIONARY =
            new PoseVelocity2d(new Vector2d(0, 0), 0);

    private final OdometryPods pods;
    private final IMU imu;
    private final double forwardInchesPerTick;
    private final double sidewaysInchesPerTick;
    private final double forwardPodLeftOffset;
    private final double sidewaysPodForwardOffset;

    private Pose2d pose;
    private OdometryPods.Reading lastReading;
    private Rotation2d lastHeading;
    private long lastSampleTime;

    public TwoPodLocalizer(HardwareMap hardwareMap, IMU imu, Pose2d initialPose) {
        pods = new OdometryPods(hardwareMap);
        this.imu = imu;
        pose = initialPose;
        forwardInchesPerTick = PARAMS.reverseForward ? -PARAMS.forwardInchesPerTick : PARAMS.forwardInchesPerTick;
        sidewaysInchesPerTick = PARAMS.reverseSideways ? -PARAMS.sidewaysInchesPerTick : PARAMS.sidewaysInchesPerTick;
        forwardPodLeftOffset = PARAMS.forwardPodLeftOffset;
        sidewaysPodForwardOffset = PARAMS.sidewaysPodForwardOffset;
    }

    @Override
    public void setPose(Pose2d pose) {
        this.pose = pose;
    }

    @Override
    public Pose2d getPose() {
        return pose;
    }

    @Override
    public PoseVelocity2d update() {
        OdometryPods.Reading reading = pods.read();
        double yaw = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(yaw)) {
            throw new IllegalStateException("Odometry IMU heading is unavailable.");
        }
        Rotation2d heading = Rotation2d.exp(yaw);
        long sampleTime = System.nanoTime();

        PoseVelocity2d velocity = STATIONARY;
        if (lastReading != null) {
            // Integer subtraction handles encoder counter rollover.
            int forwardTicks = reading.forwardTicks - lastReading.forwardTicks;
            int sidewaysTicks = reading.sidewaysTicks - lastReading.sidewaysTicks;
            double turn = heading.minus(lastHeading);

            // Robot axes: +x forward, +y left, positive heading counterclockwise.
            double dx = forwardTicks * forwardInchesPerTick + forwardPodLeftOffset * turn;
            double dy = sidewaysTicks * sidewaysInchesPerTick - sidewaysPodForwardOffset * turn;
            pose = pose.plus(new Twist2d(new Vector2d(dx, dy), turn));

            double seconds = (sampleTime - lastSampleTime) * 1e-9;
            if (seconds > 0) {
                velocity = new PoseVelocity2d(new Vector2d(dx / seconds, dy / seconds), turn / seconds);
            }
        }

        lastReading = reading;
        lastHeading = heading;
        lastSampleTime = sampleTime;
        return velocity;
    }
}
