package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.AngularVelConstraint;
import com.acmerobotics.roadrunner.IdentityPoseMap;
import com.acmerobotics.roadrunner.MinVelConstraint;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ProfileAccelConstraint;
import com.acmerobotics.roadrunner.ProfileParams;
import com.acmerobotics.roadrunner.TimeTrajectory;
import com.acmerobotics.roadrunner.Trajectory;
import com.acmerobotics.roadrunner.TrajectoryBuilder;
import com.acmerobotics.roadrunner.TrajectoryBuilderParams;
import com.acmerobotics.roadrunner.TranslationalVelConstraint;
import com.acmerobotics.roadrunner.Vector2d;
import com.acmerobotics.roadrunner.VelConstraint;

import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;

/** Tape-based route examples. X is fork-forward, Y is left, headings are CCW. */
final class AdvancedRoutes {
    enum Choice {
        STRAIGHT("24-inch straight"),
        SPLINE_LEFT("36-inch S-curve left"),
        SPLINE_RIGHT("36-inch S-curve right"),
        SCORE_AND_PARK("Score and park");

        final String label;

        Choice(String label) {
            this.label = label;
        }
    }

    static final Pose2d START = new Pose2d(0, 0, 0);

    final Pose2d approachEnd;
    final Pose2d park;
    final List<TimeTrajectory> approach;

    AdvancedRoutes(Choice choice) {
        park = choice == Choice.SCORE_AND_PARK
                ? pose(AdvancedSettings.PARK_X, AdvancedSettings.PARK_Y, AdvancedSettings.PARK_HEADING) : START;
        switch (choice) {
            case SPLINE_LEFT:
            case SPLINE_RIGHT:
                double side = choice == Choice.SPLINE_LEFT ? 1 : -1;
                approachEnd = pose(36, 0, 0);
                approach = timed(builder(START)
                        .splineToSplineHeading(pose(18, side * 8, side * 35), 0)
                        .splineToSplineHeading(approachEnd, 0));
                break;
            case SCORE_AND_PARK:
                approachEnd = pose(AdvancedSettings.SCORE_X, AdvancedSettings.SCORE_Y,
                        AdvancedSettings.SCORE_HEADING);
                approach = scoreApproach(approachEnd);
                break;
            default:
                approachEnd = pose(24, 0, 0);
                approach = line(START, approachEnd);
        }
    }

    /** Add field-measured waypoints here when planning the scoring approach. */
    private static List<TimeTrajectory> scoreApproach(Pose2d end) {
        return line(START, end);
    }

    static List<TimeTrajectory> line(Pose2d begin, Pose2d end) {
        if (end.position.minus(begin.position).norm() < 0.1) {
            // The follower can settle at a pose directly, including an in-place turn.
            return new ArrayList<>();
        }
        return timed(builder(begin).strafeToSplineHeading(end.position, end.heading.toDouble()));
    }

    static Pose2d pose(double x, double y, double degrees) {
        if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(degrees)) {
            throw new IllegalArgumentException("Route coordinates must be finite.");
        }
        return new Pose2d(x, y, Math.toRadians(degrees));
    }

    private static TrajectoryBuilder builder(Pose2d begin) {
        double speed = positive(AdvancedSettings.PATH_SPEED, "PATH_SPEED");
        double accel = positive(AdvancedSettings.PATH_ACCEL, "PATH_ACCEL");
        double cornerAccel = positive(AdvancedSettings.CORNER_ACCEL, "CORNER_ACCEL");
        double turnSpeed = Math.toRadians(positive(AdvancedSettings.PATH_TURN_SPEED, "PATH_TURN_SPEED"));
        VelConstraint curveSpeed = (pose, path, distance) -> {
            // With arc length as the parameter, |d tangent / ds| is curvature.
            Vector2d derivative = path.get(distance, 3).position.drop(2).value();
            return Math.sqrt(cornerAccel / Math.max(derivative.norm(), 1e-6));
        };
        return new TrajectoryBuilder(
                new TrajectoryBuilderParams(1e-6, new ProfileParams(0.25, 0.1, 1e-2)),
                begin, 0, new MinVelConstraint(Arrays.asList(
                        new TranslationalVelConstraint(speed), new AngularVelConstraint(turnSpeed), curveSpeed)),
                new ProfileAccelConstraint(-accel, accel), new IdentityPoseMap());
    }

    private static List<TimeTrajectory> timed(TrajectoryBuilder builder) {
        List<TimeTrajectory> segments = new ArrayList<>();
        for (Trajectory trajectory : builder.build()) {
            TimeTrajectory segment = new TimeTrajectory(trajectory);
            if (!(segment.duration > 0) || !Double.isFinite(segment.duration)) {
                throw new IllegalArgumentException("Route has an invalid motion profile.");
            }
            segments.add(segment);
        }
        return segments;
    }

    static double positive(double value, String parameter) {
        if (value <= 0 || !Double.isFinite(value)) {
            throw new IllegalArgumentException(parameter + " must be positive and finite.");
        }
        return value;
    }
}
