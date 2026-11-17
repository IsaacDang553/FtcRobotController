package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Pose2dDual;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Time;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.Vector2d;

import java.util.List;

/** Runs one feedback update per loop so other subsystems can run during motion. */
final class MotionFollower {
    static final Vector2d ZERO = new Vector2d(0, 0);
    static final PoseVelocity2d STOPPED = new PoseVelocity2d(ZERO, 0);
    private static final double SETTLE_SECONDS = 0.20;

    private final List<TimeTrajectory> segments;
    private final Pose2d end;
    private final double wheelPower;
    private final double positionTolerance;
    private final double headingTolerance;
    private final double timeLimit;

    private int segmentIndex;
    private double profileTime;
    private double startTime = Double.NaN;
    private double lastTime;
    private double stableSince = Double.NaN;
    private double progressTime;
    private Pose2d progressPose;
    private boolean finished;
    private boolean succeeded;
    private String status = "Following path";
    private Pose2d reference;

    MotionFollower(List<TimeTrajectory> segments, Pose2d end) {
        this.segments = segments;
        this.end = end;
        wheelPower = AdvancedSettings.PATH_WHEEL_POWER;
        if (!(wheelPower >= 0 && wheelPower <= 1)) {
            throw new IllegalArgumentException("PATH_WHEEL_POWER must be from 0 to 1.");
        }
        positionTolerance = AdvancedRoutes.positive(AdvancedSettings.POSITION_TOLERANCE, "POSITION_TOLERANCE");
        headingTolerance = Math.toRadians(
                AdvancedRoutes.positive(AdvancedSettings.HEADING_TOLERANCE, "HEADING_TOLERANCE"));
        double duration = 0;
        for (TimeTrajectory segment : segments) {
            duration += segment.duration;
        }
        timeLimit = 2 * duration + 4.0;
        reference = end;
    }

    PoseVelocity2d update(Pose2d pose, PoseVelocity2d velocity, double now) {
        if (finished) {
            return STOPPED;
        }
        if (wheelPower == 0) {
            return fail("Wheel power set to 0");
        }
        if (!valid(pose, velocity)) {
            return fail("Pose or velocity unavailable");
        }
        if (Double.isNaN(startTime)) {
            startTime = lastTime = progressTime = now;
            progressPose = pose;
        }
        if (now - startTime > timeLimit) {
            return fail("Route leg timed out");
        }
        double dt = Math.max(0, Math.min(0.05, now - lastTime));
        lastTime = now;

        TimeTrajectory segment = segmentIndex < segments.size() ? segments.get(segmentIndex) : null;
        boolean settling = segment == null || profileTime >= segment.duration;
        PoseVelocity2d referenceVelocity = STOPPED;
        if (settling) {
            reference = segment == null ? end : segment.path.end(1).value();
            status = "Settling at waypoint";
        } else {
            Pose2dDual<Time> point = segment.get(profileTime);
            reference = point.value();
            // Let a slower robot catch up instead of running the reference farther ahead.
            double lag = reference.position.minus(pose.position).norm();
            double angleLag = Math.abs(reference.heading.minus(pose.heading));
            double linearRate = Math.max(0, Math.min(1, (6 - lag) / 3));
            double turnRate = Math.max(0, Math.min(1, (Math.toRadians(35) - angleLag) / Math.toRadians(20)));
            double rate = Math.min(linearRate, turnRate);
            profileTime = Math.min(segment.duration, profileTime + dt * rate);
            PoseVelocity2d feedforward = point.velocity().value();
            referenceVelocity = new PoseVelocity2d(feedforward.linearVel.times(rate), feedforward.angVel * rate);
            status = rate < 0.95 ? "Catching path reference" : "Following path";
        }

        Vector2d error = reference.position.minus(pose.position);
        double headingError = reference.heading.minus(pose.heading);
        if (error.norm() > 10) {
            return fail("Off path by more than 10 inches");
        }
        boolean atWaypoint = settling && error.norm() <= positionTolerance
                && Math.abs(headingError) <= headingTolerance;
        if (atWaypoint) {
            if (!still(velocity)) {
                stableSince = Double.NaN;
            } else if (Double.isNaN(stableSince)) {
                stableSince = now;
            } else if (now - stableSince >= SETTLE_SECONDS) {
                if (segment != null && segmentIndex + 1 < segments.size()) {
                    segmentIndex++;
                    profileTime = 0;
                    progressTime = now;
                    progressPose = pose;
                } else {
                    finished = succeeded = true;
                    status = "Complete";
                }
                stableSince = Double.NaN;
            }
            return STOPPED;
        }
        stableSince = Double.NaN;

        if (now - progressTime >= 1.8) {
            if (pose.position.minus(progressPose.position).norm() < 0.20
                    && Math.abs(pose.heading.minus(progressPose.heading)) < Math.toRadians(1.0)) {
                return fail("No measured progress");
            }
            progressTime = now;
            progressPose = pose;
        }

        // Road Runner supplies velocity in field axes. The pod velocity is in robot axes.
        Vector2d fieldVelocity = pose.heading.times(velocity.linearVel);
        Vector2d fieldPower = error.times(0.065)
                .plus(referenceVelocity.linearVel.times(0.019))
                .plus(referenceVelocity.linearVel.minus(fieldVelocity).times(0.004));
        Vector2d robotPower = pose.heading.inverse().times(fieldPower);
        if (settling && error.norm() <= positionTolerance) {
            robotPower = ZERO;
        } else if (error.norm() > positionTolerance && robotPower.norm() > 1e-6
                && robotPower.norm() < 0.16 && velocity.linearVel.norm() < 1.5) {
            robotPower = robotPower.times(0.16 / robotPower.norm());
        }
        double correction = turnPower(headingError, velocity.angVel, 0.29, headingTolerance);
        double turn = settling && Math.abs(headingError) <= headingTolerance
                ? 0 : correction + 0.10 * referenceVelocity.angVel;
        return limit(robotPower, turn, wheelPower);
    }

    static double turnPower(double error, double turnRate, double maxPower, double tolerance) {
        if (Math.abs(error) <= tolerance) {
            return 0;
        }
        double power = 1.1 * error - 0.12 * turnRate;
        // A small minimum helps the drivetrain overcome stiction during the final correction.
        if (Math.abs(turnRate) < Math.toRadians(9) && Math.abs(power) < 0.13) {
            power = Math.copySign(0.13, error);
        }
        return Math.max(-maxPower, Math.min(maxPower, power));
    }

    /** Give the turn request first claim on the available wheel power. */
    static PoseVelocity2d limit(Vector2d translation, double turn, double maxPower) {
        turn = Math.max(-maxPower, Math.min(maxPower, turn));
        double translationPeak = Math.abs(translation.x) + Math.abs(translation.y);
        double available = Math.max(0, maxPower - Math.abs(turn));
        if (translationPeak > available) {
            translation = translation.times(available / translationPeak);
        }
        return new PoseVelocity2d(translation, turn);
    }

    static boolean still(PoseVelocity2d velocity) {
        return velocity.linearVel.norm() <= 1.5 && Math.abs(velocity.angVel) <= Math.toRadians(7);
    }

    static boolean valid(Pose2d pose, PoseVelocity2d velocity) {
        return Double.isFinite(pose.position.x) && Double.isFinite(pose.position.y)
                && Double.isFinite(pose.heading.toDouble())
                && Double.isFinite(velocity.linearVel.x) && Double.isFinite(velocity.linearVel.y)
                && Double.isFinite(velocity.angVel);
    }

    private PoseVelocity2d fail(String message) {
        finished = true;
        status = message;
        return STOPPED;
    }

    boolean finished() {
        return finished;
    }

    boolean succeeded() {
        return succeeded;
    }

    String status() {
        return status;
    }

    Pose2d reference() {
        return reference;
    }
}
