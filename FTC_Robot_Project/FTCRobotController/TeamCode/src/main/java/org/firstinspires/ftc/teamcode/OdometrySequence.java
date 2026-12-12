package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

import java.util.ArrayList;
import java.util.List;
import java.util.function.Consumer;

/** Follows steps from one odometry origin and blends compatible translations. */
final class OdometrySequence {
    private static final double MIN_TURN_BLEND_INCHES = 8.0;
    private static final double MAX_TURN_BLEND_DEGREES = 90.0;
    private static final double MAX_TURN_BLEND_SPAN_INCHES = 12.0;
    private static final double HOLD_POWER = 0.06;
    private static final double CORNER_POWER_SCALE_INCHES = 12.0;

    private final List<Leg> legs;

    private OdometrySequence(List<Leg> legs) {
        this.legs = legs;
    }

    static OdometrySequence parse(String steps, Pose2d start) {
        if (steps == null || steps.trim().isEmpty()) {
            throw new IllegalArgumentException("Join at least one odometry step.");
        }

        List<Leg> legs = new ArrayList<>();
        double x = start.position.x;
        double y = start.position.y;
        double heading = Math.toDegrees(start.heading.toDouble());
        String encoded = steps.trim();
        if (encoded.endsWith(";")) {
            encoded = encoded.substring(0, encoded.length() - 1);
        }
        for (String step : encoded.split(";", -1)) {
            String[] fields = step.split(",", -1);
            if (fields.length == 3 && fields[0].equals("T")) {
                double angle = value(fields[1]);
                double power = power(fields[2]);
                if (Math.abs(angle) > 360) {
                    throw new IllegalArgumentException("Turn angle must be from -360 to 360.");
                }
                if (angle != 0) {
                    requireMotionPower(power);
                    legs.add(new Leg(x, y, 0, 0, 0, heading, false, power, angle));
                    heading = Math.IEEEremainder(heading + angle, 360.0);
                }
            } else if (fields.length == 4 && fields[0].equals("M")) {
                double distance = value(fields[1]);
                double direction = Math.IEEEremainder(value(fields[2]), 360.0);
                double power = power(fields[3]);
                if (distance < 0) {
                    throw new IllegalArgumentException("Step distance must be nonnegative.");
                }
                if (distance != 0) {
                    requireMotionPower(power);
                    double radians = Math.toRadians(heading + direction);
                    double axisX = Math.cos(radians);
                    double axisY = Math.sin(radians);
                    x += distance * axisX;
                    y += distance * axisY;
                    if (!Double.isFinite(x) || !Double.isFinite(y)) {
                        throw new IllegalArgumentException("Sequence target is out of range.");
                    }
                    boolean axial = Math.abs(Math.sin(Math.toRadians(direction))) < 1e-6;
                    legs.add(new Leg(x, y, distance, axisX, axisY, heading, axial, power, 0));
                }
            } else {
                throw new IllegalArgumentException("Join the outputs of the odometry step blocks.");
            }
        }
        return new OdometrySequence(legs);
    }

    boolean run(LinearOpMode active, double radiusInches, MecanumDrive drive) {
        if (!Double.isFinite(radiusInches) || radiusInches < 0) {
            throw new IllegalArgumentException("Corner radius must be a finite nonnegative number.");
        }
        if (legs.isEmpty()) {
            return true;
        }
        OdometryMotion motion = new OdometryMotion(active, drive);
        int index = 0;
        while (index < legs.size() && active.opModeIsActive()) {
            int from = index;
            Leg first = legs.get(index);
            OdometryMotion.Result result;
            if (first.isTurn()) {
                OdometryMotion.Move turn = OdometryMotion.Move.turn("Turn", first.turnDegrees,
                        first.x, first.y, first.power);
                result = motion.run(turn, () -> !active.opModeIsActive(),
                        reading -> show(active, from, from, reading));
                index++;
            } else {
                Path path = buildPath(index, radiusInches);
                Leg end = legs.get(path.lastIndex);
                OdometryMotion.Move move = OdometryMotion.Move.drive("Drive sequence", end.x, end.y,
                        end.headingDegrees, end.axisX, end.axisY, end.axial, end.power);
                Consumer<OdometryMotion.Result> show = reading -> show(active, from, path.lastIndex, reading);
                result = path.lastIndex == from
                        ? motion.run(move, () -> !active.opModeIsActive(), show)
                        : motion.run(move, () -> !active.opModeIsActive(), show, path::setpoint);
                index = path.lastIndex + 1;
            }
            if (active.opModeIsActive()) {
                show(active, from, index - 1, result);
            }
            if (!result.complete) {
                return false;
            }
        }
        return index == legs.size() && active.opModeIsActive();
    }

    private Path buildPath(int firstIndex, double radiusInches) {
        Path path = new Path(firstIndex, legs.get(firstIndex));
        while (path.lastIndex + 1 < legs.size()) {
            Leg before = legs.get(path.lastIndex);
            int nextIndex = path.lastIndex + 1;
            Leg next = legs.get(nextIndex);
            Leg turn = null;
            if (next.isTurn()) {
                turn = next;
                if (++nextIndex == legs.size()) {
                    break;
                }
                next = legs.get(nextIndex);
            }
            if (next.isTurn()) {
                break;
            }
            double shortestLeg = Math.min(before.distance, next.distance);
            if (turn != null && (Math.abs(turn.turnDegrees) > MAX_TURN_BLEND_DEGREES
                    || shortestLeg < MIN_TURN_BLEND_INCHES)) {
                break;
            }

            double dot = before.axisX * next.axisX + before.axisY * next.axisY;
            if (dot >= 1.0 - 1e-8) {
                path.add(nextIndex, next, new Join(0, 0, 0, turn));
                continue;
            }
            if (radiusInches == 0 || dot < -1e-8) {
                break;
            }
            double cross = before.axisX * next.axisY - before.axisY * next.axisX;
            double sweep = Math.atan2(cross, dot);
            double tangent = Math.tan(Math.abs(sweep) / 2);
            // Each corner uses at most 40% of either leg, leaving room for the next corner.
            double cut = Math.min(radiusInches * tangent, 0.40 * shortestLeg);
            if (cut <= 0) {
                break;
            }
            path.add(nextIndex, next, new Join(sweep, cut / tangent, cut, turn));
        }
        path.buildSections();
        return path;
    }

    private static final class Path {
        private final List<Leg> moves = new ArrayList<>();
        private final List<Join> joins = new ArrayList<>();
        private final List<Section> sections = new ArrayList<>();
        private final List<HeadingBlend> turns = new ArrayList<>();
        private int lastIndex;
        private int sectionIndex;
        private double[] boundaries;
        private double length;

        Path(int index, Leg first) {
            moves.add(first);
            lastIndex = index;
        }

        void add(int index, Leg move, Join join) {
            moves.add(move);
            joins.add(join);
            lastIndex = index;
        }

        void buildSections() {
            boundaries = new double[moves.size() + 1];
            double cutBefore = 0;
            for (int i = 0; i < moves.size(); i++) {
                Leg leg = moves.get(i);
                Join after = i < joins.size() ? joins.get(i) : null;
                double cutAfter = after == null ? 0 : after.cut;
                double startOffset = leg.distance - cutBefore;
                double straightLength = startOffset - cutAfter;
                sections.add(new Section(length, straightLength,
                        leg.x - startOffset * leg.axisX, leg.y - startOffset * leg.axisY,
                        leg.axisX, leg.axisY, 0, 0));
                length += straightLength;
                boundaries[i + 1] = length;
                if (cutAfter > 0) {
                    double arcLength = after.radius * Math.abs(after.sweep);
                    sections.add(new Section(length, arcLength,
                            leg.x - cutAfter * leg.axisX, leg.y - cutAfter * leg.axisY,
                            leg.axisX, leg.axisY, after.radius, after.sweep));
                    boundaries[i + 1] += arcLength / 2;
                    length += arcLength;
                }
                cutBefore = cutAfter;
            }

            for (int i = 0; i < joins.size(); i++) {
                Leg turn = joins.get(i).turn;
                if (turn != null) {
                    double at = boundaries[i + 1];
                    double before = Math.min(MAX_TURN_BLEND_SPAN_INCHES, (at - boundaries[i]) / 2);
                    double after = Math.min(MAX_TURN_BLEND_SPAN_INCHES, (boundaries[i + 2] - at) / 2);
                    turns.add(new HeadingBlend(at - before, at + after, turn));
                }
            }
        }

        OdometryMotion.DriveSetpoint setpoint(Pose2d pose) {
            Section section = sections.get(sectionIndex);
            double projected = section.project(pose.position);
            while (sectionIndex + 1 < sections.size() && projected >= section.length) {
                section = sections.get(++sectionIndex);
                projected = section.project(pose.position);
            }
            double along = section.start + projected;
            Vector2d tangent = section.tangent(projected);

            Leg selected = moves.get(moves.size() - 1);
            for (int i = 0; i < moves.size(); i++) {
                if (along < boundaries[i + 1]) {
                    selected = moves.get(i);
                    break;
                }
            }

            double heading = selected.headingDegrees;
            double turnPower = HOLD_POWER;
            double wheelPower = selected.power;
            for (HeadingBlend blend : turns) {
                if (along >= blend.start && along <= blend.end) {
                    double t = (along - blend.start) / (blend.end - blend.start);
                    // Smoothstep gives zero heading rate at either end of the turn.
                    double fraction = t * t * (3 - 2 * t);
                    heading = blend.turn.headingDegrees + fraction * blend.turn.turnDegrees;
                    turnPower = blend.turn.power;
                    wheelPower = Math.min(wheelPower, blend.turn.power);
                    break;
                }
            }
            double drivePower = selected.power;
            for (Section curve : sections) {
                if (curve.radius > 0) {
                    double gap = Math.max(0, Math.max(curve.start - along, along - curve.start - curve.length));
                    double referencePower = Math.min(0.28, 0.12 + 0.015 * curve.radius);
                    double extraPower = Math.max(0, selected.power - referencePower);
                    // Larger radii carry more of the requested power through the corner.
                    double cornerPower = Math.min(selected.power, referencePower)
                            + extraPower * curve.radius / (curve.radius + CORNER_POWER_SCALE_INCHES);
                    drivePower = Math.min(drivePower, cornerPower + 0.035 * gap);
                }
            }
            return new OdometryMotion.DriveSetpoint(tangent, along, length - along,
                    section.offLine(pose.position, tangent), heading, drivePower,
                    turnPower, wheelPower);
        }
    }

    private static final class Join {
        final double sweep, radius, cut;
        final Leg turn;

        Join(double sweep, double radius, double cut, Leg turn) {
            this.sweep = sweep;
            this.radius = radius;
            this.cut = cut;
            this.turn = turn;
        }
    }

    private static final class Section {
        final double start, length, x, y, axisX, axisY, radius;
        final double signedRadius, centerX, centerY;

        Section(double start, double length, double x, double y, double axisX, double axisY,
                double radius, double sweep) {
            this.start = start;
            this.length = length;
            this.x = x;
            this.y = y;
            this.axisX = axisX;
            this.axisY = axisY;
            this.radius = radius;
            signedRadius = Math.copySign(radius, sweep);
            centerX = x - axisY * signedRadius;
            centerY = y + axisX * signedRadius;
        }

        double project(Vector2d position) {
            if (radius == 0) {
                return (position.x - x) * axisX + (position.y - y) * axisY;
            }
            // Use the angle between the initial and current radial vectors.
            double dx = position.x - centerX;
            double dy = position.y - centerY;
            double cross = (x - centerX) * dy - (y - centerY) * dx;
            double dot = (x - centerX) * dx + (y - centerY) * dy;
            return Math.atan2(cross, dot) * signedRadius;
        }

        Vector2d tangent(double projected) {
            if (radius == 0) {
                return new Vector2d(axisX, axisY);
            }
            double angle = Math.max(0, Math.min(length, projected)) / signedRadius;
            double cos = Math.cos(angle);
            double sin = Math.sin(angle);
            return new Vector2d(axisX * cos - axisY * sin, axisX * sin + axisY * cos);
        }

        double offLine(Vector2d position, Vector2d tangent) {
            double targetX = radius == 0 ? x : centerX + tangent.y * signedRadius;
            double targetY = radius == 0 ? y : centerY - tangent.x * signedRadius;
            return -tangent.y * (position.x - targetX) + tangent.x * (position.y - targetY);
        }
    }

    private static final class Leg {
        final double x, y, distance, axisX, axisY, headingDegrees, power, turnDegrees;
        final boolean axial;

        Leg(double x, double y, double distance, double axisX, double axisY, double headingDegrees,
            boolean axial, double power, double turnDegrees) {
            this.x = x;
            this.y = y;
            this.distance = distance;
            this.axisX = axisX;
            this.axisY = axisY;
            this.headingDegrees = headingDegrees;
            this.axial = axial;
            this.power = power;
            this.turnDegrees = turnDegrees;
        }

        boolean isTurn() {
            return turnDegrees != 0;
        }
    }

    private static final class HeadingBlend {
        final double start, end;
        final Leg turn;

        HeadingBlend(double start, double end, Leg turn) {
            this.start = start;
            this.end = end;
            this.turn = turn;
        }
    }

    private static void show(LinearOpMode active, int from, int to, OdometryMotion.Result result) {
        active.telemetry.addData("Sequence", result.status);
        active.telemetry.addData("Peak wheel command", "%.1f%%", 100 * result.peakWheelPower);
        active.telemetry.addData("Steps", "%d through %d", from + 1, to + 1);
        active.telemetry.addData("X / Y / heading", "%.2f in / %.2f in / %.1f deg",
                result.pose.position.x, result.pose.position.y, Math.toDegrees(result.pose.heading.toDouble()));
        active.telemetry.update();
    }

    private static double value(String input) {
        double result = Double.parseDouble(input);
        if (!Double.isFinite(result)) {
            throw new IllegalArgumentException("Sequence step values must be finite.");
        }
        return result;
    }

    private static double power(String input) {
        double result = value(input);
        if (!(result >= 0 && result <= 1)) {
            throw new IllegalArgumentException("Max motor power must be from 0 to 1.");
        }
        return result;
    }

    private static void requireMotionPower(double power) {
        if (power == 0) {
            throw new IllegalArgumentException("A step requests motion at 0% motor power.");
        }
    }
}
