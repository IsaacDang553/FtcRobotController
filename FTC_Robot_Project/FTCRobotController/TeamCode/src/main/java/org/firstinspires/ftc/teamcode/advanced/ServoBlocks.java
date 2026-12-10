package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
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

/** Owns servo and transfer-motor commands independently of flywheel initialization. */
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
    public static void transferPower(String name, double power, boolean gated) {
        Session s = session(true); if (s == null) return;
        s.setLegacyName(name);
        // Forward feed always uses RPM gating; reverse clearing may run independently.
        s.power(name, power, gated || power > 0);
    }
    public static void predictiveTransferPower(String name, double power) {
        Session s = session(true); if (s == null) return;
        s.predictivePower(name, power);
    }
    public static boolean startAutoFeed(String transfer, String intake, double maxPower, double deadline) {
        Session s = session(true);
        return s != null && s.startAutoFeed(transfer, intake, maxPower, deadline);
    }
    public static boolean autoFeedActive() {
        Session s = ACTIVE.get();
        return s != null && s.owner == linearOpMode && s.autoFeedActive();
    }
    public static void finishAutoFeed(LinearOpMode owner) {
        Session s = ACTIVE.get();
        if (s != null && s.owner == owner) s.finishAutoFeed();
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
        private ServoChannel autoTransfer, autoIntake;
        private double autoDeadline;
        private String legacyName = "";
        private String failure = "";
        private final ScheduledExecutorService monitor = Executors.newSingleThreadScheduledExecutor(task -> {
            Thread t = new Thread(task, "FTC servo monitor"); t.setDaemon(true); return t;
        });
        volatile boolean closed;
        Session(LinearOpMode owner) { this.owner = owner; sample = RpmGuard.Sample.unavailable(seconds()); }
        synchronized void startMonitor() { if (!closed) monitor.scheduleWithFixedDelay(this::poll, 0, 20, TimeUnit.MILLISECONDS); }
        private boolean usable() { return !closed && owner.isStarted() && !owner.isStopRequested(); }
        synchronized void setLegacyName(String name) {
            String next = key(name);
            if (!legacyName.equals(next)) stop(legacyName);
            legacyName = next;
        }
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
        synchronized void predictivePower(String name, double value) {
            if (!usable()) return;
            try {
                setLegacyName(name);
                ServoChannel c = resolve(name, true);
                if (c == null) return;
                monitorRpm = true;
                c.predictivePower(value);
                poll();
            } catch (RuntimeException e) { hardwareFailure(e); }
        }
        synchronized boolean startAutoFeed(String transfer, String intake, double maxPower, double deadline) {
            if (!usable()) return false;
            try {
                stopAutoFeed("Replaced by a new auto feed");
                setLegacyName(transfer);
                ServoChannel feed = resolve(transfer, true);
                if (feed == null) return false;
                ServoChannel intakeChannel = resolve(intake, true);
                if (intakeChannel == null || feed == intakeChannel) {
                    error(transfer, intakeChannel == null ? status(intake) : "Intake and transfer use the same port");
                    return false;
                }
                if (!(maxPower > 0 && maxPower <= 1) || !Double.isFinite(deadline)) {
                    error(transfer, "Check the transfer power and auto timer");
                    return false;
                }
                feed.stop("Arming auto feed");
                guard.reset();
                monitorRpm = true;
                poll();
                if (!usable() || !sample.held || seconds() >= deadline) {
                    feed.stop(!sample.held ? sample.reason : "Auto feed window ended");
                    intakeChannel.stop("Auto feed stopped");
                    return false;
                }
                autoDeadline = deadline;
                autoTransfer = feed;
                autoIntake = intakeChannel;
                feed.predictivePower(maxPower);
                intakeChannel.power(.17, false);
                poll();
                return autoFeedActive();
            } catch (RuntimeException e) { hardwareFailure(e); return false; }
        }
        synchronized boolean autoFeedActive() { return usable() && autoTransfer != null; }
        synchronized void finishAutoFeed() {
            try { stopAutoFeed("Auto feed stopped"); }
            catch (RuntimeException e) { hardwareFailure(e); }
        }
        private void stopAutoFeed(String reason) {
            if (autoTransfer == null) return;
            ServoChannel feed = autoTransfer, intake = autoIntake;
            autoTransfer = autoIntake = null;
            try { feed.stop(reason); } finally { intake.stop(reason); }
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
            try {
                ServoChannel c = aliases.get(key(name));
                if (c == null) return;
                if (c == autoTransfer || c == autoIntake) stopAutoFeed("Stopped");
                else c.stop("Stopped");
            }
            catch (RuntimeException e) { hardwareFailure(e); }
        }
        synchronized void stopAll() {
            RuntimeException problem = null;
            autoTransfer = autoIntake = null;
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
            if (k.isEmpty()) { error(k, "Enter the device configuration name"); return null; }
            Object parent; int port; CRServo cr = null; Servo position = null; DcMotor motor = null;
            if (crType) {
                cr = owner.hardwareMap.tryGet(CRServo.class, k);
                if (cr != null) {
                    parent = cr.getController(); port = cr.getPortNumber();
                } else {
                    motor = owner.hardwareMap.tryGet(DcMotor.class, k);
                    if (motor == null) { error(k, "Motor or CR servo not found: " + k); return null; }
                    if (reservedMotor(motor)) { error(k, "Cannot use a drive or flywheel motor as transfer: " + k); return null; }
                    parent = motor.getController(); port = motor.getPortNumber();
                }
            } else {
                position = owner.hardwareMap.tryGet(Servo.class, k);
                if (position == null) { error(k, "Position servo not found: " + k); return null; }
                parent = position.getController(); port = position.getPortNumber();
            }
            if (motor == null && FlywheelBlocks.legacyServoReserved(owner, parent, port)) {
                error(k, "Servo reserved by legacy FEEDER_SERVO; clear that setting to use Servos blocks"); return null;
            }
            ServoChannel c = null;
            for (ServoChannel existing : channels) {
                if (existing.matches(parent, port) && (existing.motor != null) == (motor != null)) { c = existing; break; }
            }
            if (c != null && (c.powered != null) != crType) {
                error(k, "Conflicting servo types on the same controller port"); return null;
            }
            if (c == null) {
                c = motor != null ? new ServoChannel(motor) : crType ? new ServoChannel(cr) : new ServoChannel(position);
                channels.add(c); // Include it in best-effort stop even if motor setup throws.
                c.prepareMotor();
            }
            aliases.put(k, c); errors.remove(k); return c;
        }
        private boolean reservedMotor(DcMotor selected) {
            String[] protectedNames = {AdvancedSettings.FLYWHEEL_MOTOR,
                    "frontLeft", "backLeft", "frontRight", "backRight"};
            for (String name : protectedNames) {
                if (name == null || name.trim().isEmpty()) continue;
                DcMotor protectedMotor = owner.hardwareMap.tryGet(DcMotor.class, name.trim());
                if (protectedMotor != null && protectedMotor.getController() == selected.getController()
                        && protectedMotor.getPortNumber() == selected.getPortNumber()) return true;
            }
            return false;
        }
        private synchronized void poll() {
            if (!usable()) { close(); return; }
            try {
                if (autoTransfer != null && seconds() >= autoDeadline) stopAutoFeed("Auto feed window ended");
                if (monitorRpm) {
                    sample = FlywheelBlocks.rpmSample(owner);
                    double now = seconds();
                    guard.update(now, sample);
                }
                double now = seconds();
                if (autoTransfer != null && (!sample.held || now >= autoDeadline)) {
                    stopAutoFeed(sample.held ? "Auto feed window ended" : sample.reason);
                }
                for (ServoChannel c : channels) c.update(now, guard, sample.held, sample);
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
