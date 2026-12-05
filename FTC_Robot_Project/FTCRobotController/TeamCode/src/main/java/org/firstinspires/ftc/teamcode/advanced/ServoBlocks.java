package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.util.ArrayList;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

/** Owns generic servo commands independently of flywheel initialization. */
public final class ServoBlocks extends BlocksOpModeCompanion {
    private static final String TAG = "ServoBlocks";
    private static final AtomicReference<Session> ACTIVE = new AtomicReference<>();
    private static final AtomicReference<Session> LAST = new AtomicReference<>();
    private ServoBlocks() { }

    public static void power(String name, double power, boolean gated) {
        Session s = session(true); if (s != null) s.power(name, power, gated);
    }
    public static void position(String name, double value, double rest, boolean gated) {
        Session s = session(true); if (s != null) s.position(name, value, rest, gated);
    }
    public static void pulse(String name, double power, double runMs, double timeoutMs, boolean gated) {
        Session s = session(true); if (s != null) runPulse(s, name, power, runMs, timeoutMs, gated);
    }
    private static void runPulse(Session s, String name, double power, double runMs, double timeoutMs, boolean gated) {
        PulseHandle handle = s.beginPulse(name, power, runMs, timeoutMs, gated);
        if (handle == null) return;
        try {
            while (s.owner.opModeIsActive() && !Thread.currentThread().isInterrupted() && s.active(handle)) s.owner.sleep(20);
        } finally { s.finish(handle); }
    }
    public static void stop(String name) { Session s = session(false); if (s != null) s.stop(name); }
    public static void stopAll() { Session s = session(false); if (s != null) s.stopAll(); }
    public static boolean ready() { Session s = session(true); return s != null && s.ready(); }
    public static boolean ok(String name) { Session s = readSession(); return s != null && s.ok(name); }
    public static String status(String name) { Session s = readSession(); return s == null ? "No servo command" : s.status(name); }

    // Existing Transfer blocks share the same per-device owner, avoiding competing servo writers.
    public static void legacyFeed(String name, double power, double runMs, double timeoutMs) {
        Session s = session(true); if (s == null) return;
        s.setLegacyName(name); runPulse(s, name, power, runMs, timeoutMs, true);
    }
    public static void legacyStop() { Session s = session(false); if (s != null) s.stop(s.legacyName()); }
    public static boolean legacyOk() { Session s = readSession(); return s != null && s.ok(s.legacyName()); }
    public static String legacyStatus() { Session s = readSession(); return s == null ? "No servo command" : s.status(s.legacyName()); }

    private static Session readSession() {
        LinearOpMode owner = linearOpMode;
        Session s = ACTIVE.get();
        if (s != null && s.owner == owner) return s;
        s = LAST.get(); return s != null && s.owner == owner ? s : null;
    }
    private static synchronized Session session(boolean create) {
        LinearOpMode owner = linearOpMode;
        if (owner == null || !owner.opModeIsActive()) return null;
        Session existing = ACTIVE.get();
        if (existing != null && existing.owner == owner && !existing.closed) return existing;
        if (!create) return null;
        AppUtil app = AppUtil.getInstance();
        OpModeManagerImpl manager = OpModeManagerImpl.getOpModeManagerOfActivity(app.getRootActivity());
        if (manager == null) manager = OpModeManagerImpl.getOpModeManagerOfActivity(app.getActivity());
        if (manager == null || manager.getActiveOpMode() != owner) return null;
        if (existing != null) existing.close();
        Session next = new Session(owner);
        ACTIVE.set(next); LAST.set(next);
        if (manager.registerListener(next) != owner || owner.isStopRequested()) { next.close(); return null; }
        next.startMonitor(); return next;
    }
    private static double seconds() { return System.nanoTime() * 1e-9; }
    private static String key(String name) { return name == null ? "" : name.trim(); }

    private static final class PulseHandle {
        final ServoChannel channel;
        final ReadyTransfer task;
        PulseHandle(ServoChannel channel, ReadyTransfer task) { this.channel = channel; this.task = task; }
    }
    private static final class Session implements OpModeManagerNotifier.Notifications {
        final LinearOpMode owner;
        private final Map<String, ServoChannel> aliases = new HashMap<>();
        private final Map<String, String> errors = new HashMap<>();
        private final List<ServoChannel> channels = new ArrayList<>();
        private final RpmGuard guard = new RpmGuard();
        private RpmGuard.Sample sample;
        private boolean monitorRpm;
        private String legacyName = "";
        private String failure = "";
        private final ScheduledExecutorService monitor = Executors.newSingleThreadScheduledExecutor(task -> {
            Thread t = new Thread(task, "FTC servo monitor"); t.setDaemon(true); return t;
        });
        volatile boolean closed;
        Session(LinearOpMode owner) { this.owner = owner; sample = RpmGuard.Sample.unavailable(seconds()); }
        synchronized void startMonitor() { if (!closed) monitor.scheduleWithFixedDelay(this::poll, 0, 20, TimeUnit.MILLISECONDS); }
        private boolean usable() { return !closed && owner.isStarted() && !owner.isStopRequested(); }
        synchronized void setLegacyName(String name) { legacyName = key(name); }
        synchronized String legacyName() { return legacyName; }

        synchronized void power(String name, double value, boolean gated) {
            if (!usable()) return;
            try {
                if (gated) { monitorRpm = true; poll(); }
                if (!usable()) return;
                ServoChannel c = resolve(name, true); if (c == null) return;
                if (gated && value != 0 && !sample.held) { c.fail(sample.reason); return; }
                c.power(value, gated); poll();
            } catch (RuntimeException e) { hardwareFailure(e); }
        }
        synchronized void position(String name, double value, double rest, boolean gated) {
            if (!usable()) return;
            try {
                if (gated) { monitorRpm = true; poll(); }
                if (!usable()) return;
                ServoChannel c = resolve(name, false); if (c == null) return;
                if (gated && !sample.held) { c.position(rest, rest, false); c.fail(sample.reason); return; }
                c.position(value, rest, gated); poll();
            } catch (RuntimeException e) { hardwareFailure(e); }
        }
        synchronized PulseHandle beginPulse(String name, double value, double runMs, double timeoutMs, boolean gated) {
            if (!usable()) return null;
            try {
                String error = ReadyTransfer.inputError(value, runMs, timeoutMs);
                if (!error.isEmpty()) { error(name, error); return null; }
                if (gated) { monitorRpm = true; poll(); }
                if (!usable()) return null;
                if (gated && !sample.held) { error(name, sample.reason); return null; }
                ServoChannel c = resolve(name, true); if (c == null) return null;
                ReadyTransfer task = c.pulse(value, runMs, timeoutMs, gated, seconds());
                if (task == null) return null;
                poll(); return new PulseHandle(c, task);
            } catch (RuntimeException e) { hardwareFailure(e); return null; }
        }
        synchronized boolean active(PulseHandle h) {
            if (!usable() || !h.channel.pulseActive(h.task)) return false;
            poll(); return usable() && h.channel.pulseActive(h.task);
        }
        synchronized void finish(PulseHandle h) { h.channel.finish(h.task); }
        synchronized boolean ready() { monitorRpm = true; poll(); return usable() && guard.ready(); }
        synchronized boolean ok(String name) {
            ServoChannel c = aliases.get(key(name)); return usable() && !errors.containsKey(key(name)) && c != null && c.ok();
        }
        synchronized String status(String name) {
            if (!failure.isEmpty()) return failure;
            String k = key(name); if (errors.containsKey(k)) return errors.get(k);
            ServoChannel c = aliases.get(k); return c == null ? "No servo command" : c.status();
        }
        synchronized void stop(String name) {
            try { ServoChannel c = aliases.get(key(name)); if (c != null) c.stop("Stopped"); }
            catch (RuntimeException e) { hardwareFailure(e); }
        }
        synchronized void stopAll() {
            RuntimeException problem = null;
            for (ServoChannel c : channels) {
                try { c.stop("Stopped"); } catch (RuntimeException e) { problem = e; }
            }
            monitorRpm = false; guard.reset();
            if (problem != null) throw problem;
        }
        private void error(String name, String reason) {
            String k = key(name); ServoChannel c = aliases.get(k);
            if (c != null) c.fail(reason);
            errors.put(k, reason);
        }
        private ServoChannel resolve(String name, boolean crType) {
            String k = key(name);
            if (k.isEmpty()) { error(k, "Enter the servo configuration name"); return null; }
            Object parent; int port; CRServo cr = null; Servo position = null;
            if (crType) {
                cr = owner.hardwareMap.tryGet(CRServo.class, k);
                if (cr == null) { error(k, "CR servo not found: " + k); return null; }
                parent = cr.getController(); port = cr.getPortNumber();
            } else {
                position = owner.hardwareMap.tryGet(Servo.class, k);
                if (position == null) { error(k, "Position servo not found: " + k); return null; }
                parent = position.getController(); port = position.getPortNumber();
            }
            if (FlywheelBlocks.legacyServoReserved(owner, parent, port)) {
                error(k, "Servo reserved by legacy FEEDER_SERVO; clear that setting to use Servos blocks"); return null;
            }
            ServoChannel c = null;
            for (ServoChannel existing : channels) if (existing.matches(parent, port)) { c = existing; break; }
            if (c != null && (c.cr != null) != crType) {
                error(k, "Conflicting servo types on the same controller port"); return null;
            }
            if (c == null) { c = crType ? new ServoChannel(cr) : new ServoChannel(position); channels.add(c); }
            aliases.put(k, c); errors.remove(k); return c;
        }
        private synchronized void poll() {
            if (!usable()) { close(); return; }
            try {
                if (monitorRpm) { sample = FlywheelBlocks.rpmSample(owner); guard.update(seconds(), sample); }
                double now = seconds();
                for (ServoChannel c : channels) c.update(now, guard, sample.held);
            } catch (RuntimeException e) { hardwareFailure(e); }
        }
        private void hardwareFailure(RuntimeException e) {
            failure = "Servo hardware error; controller stopped";
            RobotLog.ee(TAG, e, "Servo update failed"); close();
        }
        synchronized void close() {
            if (closed) return;
            closed = true;
            try { stopAll(); }
            catch (RuntimeException e) { RobotLog.ee(TAG, e, "Servo stop failed"); }
            finally { monitor.shutdown(); ACTIVE.compareAndSet(this, null); }
        }
        @Override public void onOpModePreInit(OpMode next) { close(); }
        @Override public void onOpModePreStart(OpMode starting) { }
        @Override public void onOpModePostStop(OpMode stopped) { if (stopped == owner) close(); }
    }
}
