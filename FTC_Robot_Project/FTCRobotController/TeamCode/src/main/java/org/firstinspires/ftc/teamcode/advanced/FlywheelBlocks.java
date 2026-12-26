package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

/** One flywheel controller for the active Blocks OpMode. */
public final class FlywheelBlocks extends BlocksOpModeCompanion {
    private static final String LOG_TAG = "FlywheelBlocks";
    private static final AtomicReference<Session> ACTIVE = new AtomicReference<>();

    private static java.lang.ref.WeakReference<LinearOpMode> modelOwner = new java.lang.ref.WeakReference<>(null);
    private static boolean selectModel;
    /** Must be selected before first RPM command in the current OpMode. */
    public static synchronized boolean useVoltageCompensatedHold(boolean enabled) {
        LinearOpMode owner=linearOpMode;
        if(owner==null||!owner.opModeIsActive())return false;
        Session s=ACTIVE.get();
        if(s!=null&&s.owner==owner&&!s.closed)return s.model==enabled;
        modelOwner=new java.lang.ref.WeakReference<>(owner);selectModel=enabled;return true;
    }
    private FlywheelBlocks() {
    }

    public static void setFlywheelRpm(double rpm) {
        Session session = getSession(rpm != 0, true);
        if (session != null) {
            session.setRpm(rpm);
        }
    }

    public static void holdFlywheelRpm(double rpm, double extraRpm) {
        if (rpm == 0) {
            setFlywheelRpm(0);
            return;
        }
        if (!Double.isFinite(extraRpm) || extraRpm <= 0) {
            setFlywheelRpm(0);
            LinearOpMode owner = linearOpMode;
            if (owner != null) {
                owner.telemetry.addData("Flywheel", "Enter a positive allowed extra RPM");
            }
            return;
        }
        Session session = getSession(true, false);
        if (session != null) {
            session.setRpm(rpm, extraRpm);
        }
    }

    public static void updateFlywheelToggle(double rpm, boolean togglePressed, boolean stopPressed) {
        Session session = getSession(true, true);
        if (session != null) {
            session.updateToggle(rpm, togglePressed, stopPressed);
        }
    }

    public static boolean flywheelReady() {
        Session session = getSession(false, false);
        return session != null && session.ready();
    }

    public static void showFlywheelShotTelemetry() {
        LinearOpMode owner = linearOpMode;
        if (owner == null || !owner.isStarted() || owner.isStopRequested()) {
            return;
        }
        Session session = getSession(false, false);
        if (session == null || !session.addShotTelemetry()) {
            owner.telemetry.addData("Flywheel", "OFF");
        }
        owner.telemetry.update();
    }

    public static boolean waitForFlywheel(double timeoutSeconds) {
        Session session = getSession(false, false);
        if (session == null || !Double.isFinite(timeoutSeconds) || timeoutSeconds <= 0) {
            return false;
        }
        double deadline = seconds() + timeoutSeconds;
        while (session.owner.opModeIsActive() && session.waiting() && seconds() < deadline) {
            if (session.ready()) {
                return true;
            }
            session.owner.sleep(20);
        }
        if (session.ready()) {
            return true;
        }
        session.setRpm(0);
        return false;
    }

    public static boolean tryFeedOneBall() {
        Session session = getSession(false, false);
        return session != null && session.requestFeed();
    }

    public static void feedTransfer(String name, double power, double runMs, double timeoutMs) {
        ServoBlocks.legacyFeed(name, power, runMs, timeoutMs);
    }
    public static void stopTransfer() { ServoBlocks.legacyStop(); }
    public static boolean transferOk() { return ServoBlocks.legacyOk(); }
    public static String transferStatus() { return ServoBlocks.legacyStatus(); }

    public static void holdForAuto(double rpm, double tolerance, double deadline) {
        Session s = getSession(true, false);
        if (s != null) s.holdForAuto(rpm, tolerance, deadline);
    }
    public static void finishAutoHold(LinearOpMode owner) {
        Session s = ACTIVE.get();
        if (s != null && s.owner == owner) s.close();
    }

    static RpmGuard.Sample rpmSample(LinearOpMode expectedOwner) {
        Session s = ACTIVE.get();
        return s != null && s.owner == expectedOwner && !s.closed
                ? s.sample() : RpmGuard.Sample.unavailable(seconds());
    }
    static boolean legacyServoReserved(LinearOpMode expectedOwner, Object controller, int port) {
        Session s = ACTIVE.get();
        return s != null && s.owner == expectedOwner && !s.closed && s.ownsFeeder(controller, port);
    }

    private static synchronized Session getSession(boolean create, boolean withFeeder) {
        LinearOpMode owner = linearOpMode;
        if (owner == null || !owner.opModeIsActive()) {
            return null;
        }
        Session existing = ACTIVE.get();
        if (existing != null && existing.owner == owner && !existing.closed) {
            return existing;
        }
        if (!create) {
            return null;
        }
        AppUtil app = AppUtil.getInstance();
        OpModeManagerImpl manager = OpModeManagerImpl.getOpModeManagerOfActivity(app.getRootActivity());
        if (manager == null) {
            manager = OpModeManagerImpl.getOpModeManagerOfActivity(app.getActivity());
        }
        if (manager == null || manager.getActiveOpMode() != owner) {
            owner.telemetry.addData("Flywheel", "Waiting for the active Blocks OpMode");
            return null;
        }
        if (existing != null) {
            existing.close();
        }
        Session next = new Session(owner, withFeeder, modelOwner.get()==owner && selectModel);
        ACTIVE.set(next);
        if (manager.registerListener(next) != owner || owner.isStopRequested()) {
            next.close();
            return null;
        }
        next.startMonitor();
        return next;
    }

    private static double seconds() {
        return System.nanoTime() * 1e-9;
    }

    private static final class Session implements OpModeManagerNotifier.Notifications {
        final LinearOpMode owner;
        final boolean model;
        private final FlywheelShooter shooter;
        private final FlywheelToggle toggle = new FlywheelToggle();
        private final ScheduledExecutorService monitor = Executors.newSingleThreadScheduledExecutor(task -> {
            Thread thread = new Thread(task, "FTC Blocks flywheel");
            thread.setDaemon(true);
            return thread;
        });
        private double requestedRpm;
        private double displayedRpm;
        private double autoDeadline = Double.POSITIVE_INFINITY;
        private Object holdSource = new Object();
        volatile boolean closed;

        Session(LinearOpMode owner, boolean withFeeder, boolean model) {
            this.owner = owner;
            this.model=model;
            shooter = FlywheelShooter.open(owner.hardwareMap, withFeeder && !model);
            if(model)shooter.enableVoltageHold(owner.hardwareMap);
            // Let the Hub's velocity loop reach and hold the selected RPM directly. Cutting its
            // target to zero on each overspeed creates coast/restart cycles around a tight band.
            shooter.setRampRate(0);
            shooter.setOverspeedCoasting(false);
            // Keep the legacy fixed-duration kick disabled. The trim helper uses a separate,
            // feedback-ended recovery boost after confirmed RPM drops in the fast profile.
            shooter.setRecoveryAssist(false);
            // Correct persistent measured offset without changing the requested shot RPM or its READY band.
            shooter.setVelocityTrimEnabled(AdvancedSettings.BLOCKS_FLYWHEEL_AUTO_TRIM);
            shooter.setReadySettleSeconds(model?.5:AdvancedSettings.BLOCKS_RPM_SETTLE_SECONDS);
            shooter.setSpinupAssist(AdvancedSettings.BLOCKS_FLYWHEEL_SPINUP_ASSIST);
            shooter.setFastResponse(AdvancedSettings.BLOCKS_FLYWHEEL_FAST_RESPONSE);
        }

        synchronized void startMonitor() {
            if (!closed) {
                // The Hub regulates speed continuously; this timer checks readiness and faults.
                monitor.scheduleWithFixedDelay(this::poll, 0, 20, TimeUnit.MILLISECONDS);
            }
        }

        void setRpm(double rpm) {
            setRpm(rpm, Double.POSITIVE_INFINITY);
        }

        synchronized void setRpm(double rpm, double extraRpm) {
            if (usable()) {
                toggle.update(false, true);
                applyRpm(rpm, extraRpm);
            }
        }
        synchronized void holdForAuto(double rpm, double tolerance, double deadline) {
            if (!Double.isFinite(deadline) || seconds() >= deadline) {
                close();
                return;
            }
            autoDeadline = deadline;
            setRpm(rpm, tolerance);
        }

        synchronized void updateToggle(double rpm, boolean pressed, boolean stopPressed) {
            if (usable()) {
                applyRpm(toggle.update(pressed, stopPressed) ? rpm : 0, Double.POSITIVE_INFINITY);
            }
        }

        private void applyRpm(double rpm, double extraRpm) {
            if (shooter.validRpm(rpm)) {
                displayedRpm = rpm;
            }
            // The explicit Blocks value is the selected tolerance, rather than a second
            // ceiling underneath the default 30 RPM. Keep the shared low-speed guard.
            boolean toleranceChanged = shooter.setToleranceRpm(Double.isFinite(extraRpm)
                    ? extraRpm : AdvancedSettings.RPM_TOLERANCE);
            boolean marginChanged = shooter.setOverspeedMargin(Double.POSITIVE_INFINITY);
            if (rpm != requestedRpm || toleranceChanged || marginChanged) {
                // A quick OFF/ON between transfer polls still starts a new readiness interval.
                holdSource = new Object();
                requestedRpm = rpm;
                shooter.update(seconds(), requestedRpm, true, false);
            }
        }

        synchronized boolean ready() {
            // Recheck before returning a shot cue, even between monitor callbacks.
            poll();
            return usable() && shooter.rpmReady();
        }

        synchronized boolean addShotTelemetry() {
            poll();
            if (!usable()) {
                return false;
            }
            shooter.showShotTelemetry(owner.telemetry, displayedRpm);
            return true;
        }

        synchronized boolean waiting() {
            return usable() && shooter.validRpm(requestedRpm) && !shooter.faulted();
        }

        synchronized boolean requestFeed() {
            if (!ready()) {
                return false;
            }
            shooter.update(seconds(), requestedRpm, true, true);
            return shooter.feeding();
        }

        synchronized RpmGuard.Sample sample() {
            poll();
            boolean held = usable() && shooter.validRpm(requestedRpm) && !shooter.faulted();
            String reason = shooter.faulted() ? shooter.status()
                    : held ? "Waiting for steady RPM" : "Start a valid RPM hold first";
            return new RpmGuard.Sample(holdSource, shooter.sampleTime(), requestedRpm, shooter.actualRpm(),
                    shooter.toleranceRpm(requestedRpm), shooter.settleSeconds(), held, shooter.rpmReady(), reason,
                    shooter.commandRpm());
        }
        synchronized boolean ownsFeeder(Object controller, int port) { return shooter.ownsFeeder(controller, port); }

        private boolean usable() {
            return !closed && owner.isStarted() && !owner.isStopRequested();
        }

        private synchronized void poll() {
            if (!usable() || seconds() >= autoDeadline) {
                close();
                return;
            }
            // Keep sampling after OFF or a fault so actual RPM follows spin-down.
            // update() leaves a fault latched until an explicit zero target clears it.
            try {
                shooter.update(seconds(), requestedRpm, true, false);
            } catch (RuntimeException failure) {
                RobotLog.ee(LOG_TAG, failure, "Flywheel update failed");
                close();
            }
        }

        synchronized void close() {
            if (closed) {
                return;
            }
            closed = true;
            try {
                shooter.stop();
            } catch (RuntimeException failure) {
                RobotLog.ee(LOG_TAG, failure, "Flywheel stop failed");
            } finally {
                monitor.shutdown();
                ACTIVE.compareAndSet(this, null);
            }
        }

        @Override
        public void onOpModePreInit(OpMode next) {
            close();
        }

        @Override
        public void onOpModePreStart(OpMode starting) {
        }

        @Override
        public void onOpModePostStop(OpMode stopped) {
            if (owner == stopped) {
                close();
            }
        }
    }
}
