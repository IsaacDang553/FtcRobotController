package org.firstinspires.ftc.teamcode.advanced;

import java.util.ArrayList;
import java.util.Comparator;
import java.util.List;

/** Ideal projectile seed plus corrections learned only from operator-confirmed makes. */
final class HiveShotModel {
    static final double GRAVITY_INCHES_S2 = 386.0886;
    final double angleDegrees = HiveShotSettings.LAUNCH_ANGLE_DEG;
    final double minRpm = HiveShotSettings.MIN_AUTO_RPM;
    final double maxRpm = Math.min(HiveShotSettings.MAX_AUTO_RPM, AdvancedSettings.MAX_WHEEL_RPM);
    final double maxApproach = HiveShotSettings.MAX_APPROACH_DEG;
    final double openingWidth = HiveShotSettings.OPENING_WIDTH_INCHES;
    final double ballDiameter = HiveShotSettings.BALL_DIAMETER_INCHES;
    final double margin = HiveShotSettings.OPENING_MARGIN_INCHES;
    final double baseAimTolerance = HiveAimSettings.AIM_TOLERANCE_DEG;

    HiveShotModel() {
        if (!HiveAim.finite(minRpm, maxRpm, maxApproach, openingWidth, ballDiameter, margin, baseAimTolerance)
                || minRpm <= 0 || maxRpm < minRpm || maxApproach <= 0 || maxApproach >= 85
                || openingWidth <= ballDiameter || ballDiameter <= 0 || margin < 0 || baseAimTolerance <= 0)
            throw new IllegalArgumentException("Check adaptive RPM and opening limits");
    }

    Solution solve(List<Point> samples, double range, double height, double approach) {
        String geometry = geometryProblem(range, approach);
        if (geometry != null) return Solution.blocked(geometry);
        if (!Double.isFinite(angleDegrees) || angleDegrees <= 0 || angleDegrees >= 85)
            return Solution.blocked("SET LAUNCH ANGLE");
        if (!Double.isFinite(height)) return Solution.blocked("SET RELEASE HEIGHT OR CAMERA OFFSET");
        double speed = requiredSpeed(range, height, angleDegrees);
        if (!Double.isFinite(speed)) return Solution.blocked("FIXED ANGLE CANNOT REACH THIS POINT");
        if (samples == null || samples.isEmpty()) return Solution.blocked("SAVE 2250 RPM WALL SHOT WITH Y");
        List<Point> usable = new ArrayList<>();
        for (Point p : samples)
            if (p.valid() && Double.isFinite(requiredSpeed(p.range, p.height, angleDegrees))) usable.add(p);
        if (usable.isEmpty()) return Solution.blocked("RESAVE SHOT CALIBRATION");
        usable.sort(Comparator.comparingDouble(p -> metric(p, range, height, approach)));
        Point nearest = usable.get(0);
        double scale = 0, trim = 0, weights = 0;
        // Exact calibration points reproduce their measured RPM. Away from them,
        // blend up to four measured RPM/ideal-speed gains, with signed side angle.
        for (int i = 0; i < Math.min(4, usable.size()); i++) {
            Point p = usable.get(i);
            double distance = metric(p, range, height, approach);
            double gain = p.rpm / requiredSpeed(p.range, p.height, angleDegrees);
            if (distance < 1e-10) { scale = gain; trim = p.trim; weights = 1; break; }
            double weight = 1 / distance;
            scale += gain * weight; trim += p.trim * weight; weights += weight;
        }
        double rpm = speed * scale / weights;
        double yawTrim = trim / weights;
        if (!HiveAim.finite(rpm, yawTrim) || rpm < minRpm || rpm > maxRpm)
            return Solution.blocked("REQUIRED RPM OUTSIDE LIMITS");
        boolean nearby = Math.abs(nearest.range - range) <= 1.5 && Math.abs(nearest.height - height) <= 1.5
                && Math.abs(nearest.approach - approach) <= 5;
        double theta = Math.toRadians(angleDegrees);
        double flightTime = range / (speed * Math.cos(theta));
        double entryAngle = Math.toDegrees(Math.atan2(speed * Math.sin(theta) - GRAVITY_INCHES_S2 * flightTime,
                speed * Math.cos(theta)));
        return new Solution(true, "", nearby ? "KNOWN" : "MODEL", rpm, yawTrim,
                aimTolerance(range, approach), flightTime, entryAngle);
    }

    Solution manual(double rpm, double range, double approach, double yawTrim) {
        String problem = geometryProblem(range, approach);
        if (problem != null) return Solution.blocked(problem);
        if (!Double.isFinite(rpm) || rpm < minRpm || rpm > maxRpm) return Solution.blocked("RPM OUTSIDE LIMITS");
        return new Solution(true, "", "MANUAL", rpm, yawTrim, aimTolerance(range, approach), Double.NaN, Double.NaN);
    }

    Solution offset(Solution s, double extraRpm) {
        if (!s.valid) return s;
        double rpm = s.rpm + extraRpm;
        if (!HiveAim.finite(rpm, extraRpm) || rpm < minRpm || rpm > maxRpm)
            return Solution.blocked("TRIM PUTS RPM OUTSIDE LIMITS");
        return new Solution(true, "", extraRpm == 0 ? s.source : "TUNING", rpm, s.yawTrim,
                s.aimTolerance, s.flightTime, s.entryAngle);
    }

    String geometryProblem(double range, double approach) {
        if (!HiveAim.finite(range, approach) || range <= 0) return "WAIT FOR OPENING POSE";
        if (Math.abs(approach) > maxApproach) return "APPROACH TOO FAR TO THE SIDE";
        if (clearHalfWidth(approach) <= 0) return "NOT ENOUGH OPENING CLEARANCE";
        return null;
    }

    double aimTolerance(double range, double approach) {
        return Math.min(baseAimTolerance, Math.toDegrees(Math.atan2(clearHalfWidth(approach), range)));
    }

    private double clearHalfWidth(double approach) {
        return openingWidth * Math.cos(Math.toRadians(approach)) / 2 - ballDiameter / 2 - margin;
    }

    static double requiredSpeed(double range, double height, double angleDegrees) {
        if (!HiveAim.finite(range, height, angleDegrees) || range <= 0 || angleDegrees <= 0 || angleDegrees >= 85)
            return Double.NaN;
        double theta = Math.toRadians(angleDegrees);
        double clearance = range * Math.tan(theta) - height;
        if (clearance <= 0.01) return Double.NaN;
        return Math.sqrt(GRAVITY_INCHES_S2 * range * range / (2 * Math.cos(theta) * Math.cos(theta) * clearance));
    }

    private static double metric(Point p, double range, double height, double approach) {
        double d = (p.range - range) / 12, h = (p.height - height) / 3, a = (p.approach - approach) / 15;
        return d * d + h * h + a * a;
    }

    static final class Point {
        final double range, height, approach, rpm, trim;
        Point(double range, double height, double approach, double rpm, double trim) {
            this.range = range; this.height = height; this.approach = approach; this.rpm = rpm; this.trim = trim;
        }
        boolean valid() { return HiveAim.finite(range, height, approach, rpm, trim) && range > 0 && rpm > 0
                && Math.abs(approach) < 85 && Math.abs(trim) <= 30; }
    }

    static final class Solution {
        final boolean valid;
        final String reason, source;
        final double rpm, yawTrim, aimTolerance, flightTime, entryAngle;
        Solution(boolean valid, String reason, String source, double rpm, double yawTrim,
                 double aimTolerance, double flightTime, double entryAngle) {
            this.valid = valid; this.reason = reason; this.source = source; this.rpm = rpm;
            this.yawTrim = yawTrim; this.aimTolerance = aimTolerance; this.flightTime = flightTime; this.entryAngle = entryAngle;
        }
        static Solution blocked(String reason) {
            return new Solution(false, reason, "--", Double.NaN, 0, HiveAimSettings.AIM_TOLERANCE_DEG, Double.NaN, Double.NaN);
        }
    }

    /** Stable command while stopped, smooth tracking while moving, fixed command during feed. */
    static final class Target {
        final double deadband = HiveShotSettings.TARGET_DEADBAND_RPM;
        final double rounding = HiveShotSettings.TARGET_ROUNDING_RPM;
        final double lostHold = HiveShotSettings.LOST_TARGET_HOLD_SECONDS;
        private double command, filtered = Double.NaN, lastValid = Double.NEGATIVE_INFINITY;
        private boolean holding;
        Target() {
            if (!HiveAim.finite(deadband, rounding, lostHold) || deadband < 0 || rounding <= 0 || lostHold < 0)
                throw new IllegalArgumentException("Check RPM target tracking settings");
        }
        double update(double now, double wanted, boolean valid, boolean still, boolean feeding) {
            if (feeding) return command;
            if (!valid || !Double.isFinite(wanted) || wanted <= 0) {
                if (now - lastValid > lostHold) { command = 0; filtered = Double.NaN; holding = false; }
                return command;
            }
            lastValid = now;
            filtered = Double.isNaN(filtered) ? wanted : filtered + .25 * (wanted - filtered);
            if (still) {
                if (!holding || Math.abs(wanted - command) > deadband) command = round(wanted);
                holding = true;
            } else { command = round(filtered); holding = false; }
            return command;
        }
        void reset() { command = 0; filtered = Double.NaN; holding = false; lastValid = Double.NEGATIVE_INFINITY; }
        private double round(double value) { return Math.round(value / rounding) * rounding; }
    }
}
