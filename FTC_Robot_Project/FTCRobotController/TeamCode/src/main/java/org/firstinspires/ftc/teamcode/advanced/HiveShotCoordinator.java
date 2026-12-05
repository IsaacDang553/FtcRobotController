package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import java.io.*;
import java.util.*;

/** Per-CELL calibration, automatic shot solutions, and one readiness gate. */
final class HiveShotCoordinator implements AutoCloseable {
    static final String READY = "READY";
    static final String REFERENCE_FILE = "HiveAdaptiveCalibration.properties";
    static final String LOG_FILE = "HiveAdaptiveShots.csv";
    private static final String HEADER = "epoch_ms,event,cluster,tags_percent,frame_age_ms,cell_roll_deg,range_in,"
            + "height_delta_in,approach_deg,launch_angle_deg,solution,model_rpm,command_rpm,actual_rpm,tolerance_rpm,"
            + "operator_trim_rpm,aim_error_deg,aim_tolerance_deg,yaw_trim_deg,flight_s,entry_angle_deg,"
            + "rpm_ready,shot_state,feeder_configured,calibration_points,odom_x_in,odom_y_in,heading_deg,"
            + "speed_in_s,turn_deg_s,battery_v,current_a,mount";
    final HiveShotModel model = new HiveShotModel();
    final double maxSpeed = HiveAimSettings.MAX_SHOT_SPEED;
    final double maxTurn = Math.toRadians(HiveAimSettings.MAX_SHOT_TURN_DEG);
    final double maxTrim = HiveAimSettings.MAX_REFERENCE_TRIM_DEG;
    final double rpmMatch = HiveShotSettings.AUTO_RPM_MATCH_TOLERANCE;
    private final File directory;
    private final String fingerprint;
    private final Map<String, List<HiveShotModel.Point>> samples = new HashMap<>();
    private BufferedWriter writer;
    private String logStatus = "Recording";
    private double nextSample, lastFlush, manualWaitUntil;

    HiveShotCoordinator(File directory, String fingerprint) {
        this.directory = directory; this.fingerprint = fingerprint;
        if (!HiveAim.finite(maxSpeed, maxTurn, maxTrim, rpmMatch) || maxSpeed <= 0 || maxTurn <= 0
                || maxTrim <= 0 || maxTrim > 30 || rpmMatch <= 0)
            throw new IllegalArgumentException("Check Hive shot limits");
        load();
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("Data directory unavailable");
            File file = new File(directory, LOG_FILE);
            boolean append = file.isFile() && file.length() > 0;
            if (append) try (BufferedReader reader = new BufferedReader(new FileReader(file))) {
                if (!HEADER.equals(reader.readLine())) throw new IOException("Existing log schema differs");
            }
            writer = new BufferedWriter(new FileWriter(file, true));
            if (!append) { writer.write(HEADER); writer.newLine(); writer.flush(); }
        } catch (IOException failure) { logStatus = "Log unavailable: " + failure.getMessage(); }
    }

    HiveShotModel.Solution solution(HiveAim aim, boolean auto, double manualRpm, double rpmTrim) {
        if (auto) {
            HiveShotModel.Solution s = model.solve(allPoints(aim.cluster()), aim.range(), aim.heightDelta(), aim.approachDegrees());
            if (s.valid && s.source.equals("KNOWN") && !nearLocalPoint(aim))
                s = new HiveShotModel.Solution(true, "", "MODEL", s.rpm, s.yawTrim, s.aimTolerance, s.flightTime, s.entryAngle);
            return model.offset(s, rpmTrim);
        }
        List<HiveShotModel.Point> points = samples.get(aim.cluster());
        double trim = points == null || points.isEmpty() ? 0 : points.get(0).trim;
        return model.manual(manualRpm, aim.range(), aim.approachDegrees(), trim);
    }

    int pointCount(String cluster) { List<HiveShotModel.Point> p = samples.get(cluster); return p == null ? 0 : p.size(); }
    int totalPointCount() { int count = 0; for (List<HiveShotModel.Point> p : samples.values()) count += p.size(); return count; }
    private List<HiveShotModel.Point> allPoints(String preferred) {
        List<HiveShotModel.Point> p = new ArrayList<>();
        if (samples.containsKey(preferred)) p.addAll(samples.get(preferred));
        for (String name : new String[]{"BLUE SCORING", "BLUE AUDIENCE", "RED SCORING", "RED AUDIENCE"})
            if (!name.equals(preferred) && samples.containsKey(name)) p.addAll(samples.get(name));
        return p;
    }
    private boolean nearLocalPoint(HiveAim aim) {
        List<HiveShotModel.Point> p = samples.get(aim.cluster());
        if (p != null) for (HiveShotModel.Point s : p)
            if (Math.abs(s.range - aim.range()) <= 1.5 && Math.abs(s.height - aim.heightDelta()) <= 1.5
                    && Math.abs(s.approach - aim.approachDegrees()) <= 5) return true;
        return false;
    }
    boolean rpmReady(FlywheelShooter shooter, HiveShotModel.Solution s, double command) {
        return shooter.rpmReady() && s.valid
                && Math.abs(shooter.actualRpm() - s.rpm) <= shooter.toleranceRpm(command);
    }

    String saveReference(HiveAim aim, PoseVelocity2d velocity, boolean neutral, double rpm) {
        if (!aim.mountConfirmed) return "Set MOUNT_CONFIRMED first";
        if (!aim.stable()) return "Wait for a stable upright CELL";
        if (!still(velocity, neutral)) return "Stop before saving a known make";
        if (!Double.isFinite(model.angleDegrees) || model.angleDegrees <= 0 || model.angleDegrees >= 85)
            return "Set measured LAUNCH_ANGLE_DEG first";
        if (!HiveAim.finite(aim.range(), aim.heightDelta(), aim.approachDegrees(), aim.rawErrorDegrees(), rpm))
            return "Set release height/camera offset and check opening pose";
        String geometry = model.geometryProblem(aim.range(), aim.approachDegrees());
        if (geometry != null) return geometry;
        if (rpm < model.minRpm || rpm > model.maxRpm) return "Calibration RPM outside limits";
        if (!Double.isFinite(HiveShotModel.requiredSpeed(aim.range(), aim.heightDelta(), model.angleDegrees)))
            return "Exit angle cannot reach this reference; check measurements";
        if (Math.abs(aim.rawErrorDegrees()) > maxTrim) return "Check camera/launcher yaw before saving";
        HiveShotModel.Point p = new HiveShotModel.Point(aim.range(), aim.heightDelta(), aim.approachDegrees(), rpm, aim.rawErrorDegrees());
        List<HiveShotModel.Point> old = samples.get(aim.cluster());
        List<HiveShotModel.Point> points = old == null ? new ArrayList<>() : new ArrayList<>(old);
        int replace = -1;
        for (int i = 0; i < points.size(); i++) {
            HiveShotModel.Point q = points.get(i);
            if (Math.abs(q.range - p.range) <= .5 && Math.abs(q.height - p.height) <= .5
                    && Math.abs(q.approach - p.approach) <= 2) { replace = i; break; }
        }
        if (replace >= 0) points.set(replace, p);
        else { if (points.size() >= 64) points.remove(1); points.add(p); }
        samples.put(aim.cluster(), points);
        try { persist(); return points.size() == 1 ? "Wall-shot anchor saved" : "Successful shot point saved"; }
        catch (IOException failure) {
            if (old == null) samples.remove(aim.cluster()); else samples.put(aim.cluster(), old);
            return "Calibration save failed";
        }
    }

    String state(HiveAim aim, PoseVelocity2d velocity, boolean neutral, boolean aimHeld,
                 boolean spin, boolean rpmReady, boolean feeding, double commandRpm,
                 HiveShotModel.Solution solution, double now) {
        if (!aim.mountConfirmed) return "SET CAMERA MOUNT";
        if (!aim.stable()) return aim.trackingState();
        if (!solution.valid) return solution.reason;
        if (!aimHeld) return "HOLD LB TO AIM";
        if (!aim.aimed()) return "ALIGNING";
        if (!still(velocity, neutral)) return "STOP TO SHOOT";
        if (!spin) return "X TO SPIN FLYWHEEL";
        if (feeding) return "FEEDING";
        if (Math.abs(commandRpm - solution.rpm) > rpmMatch) return "UPDATING RPM TARGET";
        if (!rpmReady || now < manualWaitUntil) return "RPM RECOVERY";
        return READY;
    }

    boolean still(PoseVelocity2d velocity, boolean neutral) {
        return neutral && velocity != null && HiveAim.finite(velocity.linearVel.x, velocity.linearVel.y, velocity.angVel)
                && velocity.linearVel.norm() <= maxSpeed && Math.abs(velocity.angVel) <= maxTurn;
    }
    void markManualShot(double now) { manualWaitUntil = now + .35; }

    void record(double now, String event, HiveAim aim, FlywheelShooter shooter, Pose2d pose,
                PoseVelocity2d velocity, double command, double trim, HiveShotModel.Solution s, String state) {
        if (writer == null || "SAMPLE".equals(event) && now < nextSample) return;
        nextSample = now + .10;
        try {
            writer.write(System.currentTimeMillis() + "," + q(event) + "," + q(aim.cluster()) + "," + aim.percent()
                    + "," + n(aim.ageSeconds() * 1000) + "," + n(aim.roll()) + "," + n(aim.range())
                    + "," + n(aim.heightDelta()) + "," + n(aim.approachDegrees()) + "," + n(model.angleDegrees)
                    + "," + q(s.source) + "," + n(s.rpm) + "," + n(command) + "," + n(shooter.actualRpm())
                    + "," + n(shooter.toleranceRpm(command)) + "," + n(trim) + "," + n(aim.errorDegrees())
                    + "," + n(s.aimTolerance) + "," + n(s.yawTrim) + "," + n(s.flightTime) + "," + n(s.entryAngle)
                    + "," + shooter.rpmReady() + "," + q(state) + "," + shooter.canFeed() + "," + totalPointCount()
                    + "," + n(pose.position.x) + "," + n(pose.position.y) + "," + n(Math.toDegrees(pose.heading.toDouble()))
                    + "," + n(velocity.linearVel.norm()) + "," + n(Math.toDegrees(velocity.angVel))
                    + "," + n(shooter.batteryVolts()) + "," + n(shooter.currentAmps()) + "," + q(fingerprint));
            writer.newLine();
            if (!"SAMPLE".equals(event) || now - lastFlush >= 1) { writer.flush(); lastFlush = now; }
        } catch (IOException failure) {
            logStatus = "Log write failed";
            try { writer.close(); } catch (IOException ignored) { }
            writer = null;
        }
    }

    private void load() {
        File file = new File(directory, REFERENCE_FILE);
        if (!file.isFile()) return;
        Properties p = new Properties();
        try (FileInputStream input = new FileInputStream(file)) {
            p.load(input);
            if (!fingerprint.equals(p.getProperty("mount")) || !"2".equals(p.getProperty("schema"))) return;
            for (String name : new String[]{"BLUE SCORING", "BLUE AUDIENCE", "RED SCORING", "RED AUDIENCE"}) {
                List<HiveShotModel.Point> points = new ArrayList<>();
                int count = Math.max(0, Math.min(64, Integer.parseInt(p.getProperty(name + ".count", "0"))));
                for (int i = 0; i < count; i++) {
                    String[] data = p.getProperty(name + "." + i, "").split(",");
                    if (data.length != 5) continue;
                    HiveShotModel.Point point = new HiveShotModel.Point(Double.parseDouble(data[0]), Double.parseDouble(data[1]),
                            Double.parseDouble(data[2]), Double.parseDouble(data[3]), Double.parseDouble(data[4]));
                    if (point.valid() && Math.abs(point.trim) <= maxTrim && point.rpm >= model.minRpm
                            && point.rpm <= model.maxRpm) points.add(point);
                }
                if (!points.isEmpty()) samples.put(name, points);
            }
        } catch (IOException | IllegalArgumentException badFile) { samples.clear(); }
    }

    private void persist() throws IOException {
        if (!directory.isDirectory() && !directory.mkdirs()) throw new IOException("No data directory");
        Properties p = new Properties(); p.setProperty("mount", fingerprint); p.setProperty("schema", "2");
        for (Map.Entry<String, List<HiveShotModel.Point>> e : samples.entrySet()) {
            p.setProperty(e.getKey() + ".count", Integer.toString(e.getValue().size()));
            for (int i = 0; i < e.getValue().size(); i++) {
                HiveShotModel.Point s = e.getValue().get(i);
                p.setProperty(e.getKey() + "." + i, s.range + "," + s.height + "," + s.approach + "," + s.rpm + "," + s.trim);
            }
        }
        File tmp = new File(directory, REFERENCE_FILE + ".tmp");
        try (FileOutputStream out = new FileOutputStream(tmp)) { p.store(out, "Operator-confirmed makes, not simulated scores"); out.getFD().sync(); }
        if (!tmp.renameTo(new File(directory, REFERENCE_FILE))) throw new IOException("Calibration rename failed");
    }
    String logStatus() { return logStatus; }
    private static String n(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.4f", v) : ""; }
    private static String q(String v) { return "\"" + v.replace("\"", "\"\"") + "\""; }
    @Override public void close() { if (writer != null) { try { writer.close(); } catch (IOException ignored) { } writer = null; } }
}
