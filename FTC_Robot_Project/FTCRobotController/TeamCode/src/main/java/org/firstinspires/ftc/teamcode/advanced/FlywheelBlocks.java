package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.util.RobotLog;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportClassToBlocks;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

/** One flywheel controller for the active Blocks OpMode. */
@ExportClassToBlocks
public final class FlywheelBlocks extends BlocksOpModeCompanion {
    private static final String LOG_TAG = "FlywheelBlocks";
    private static final AtomicReference<Session> ACTIVE = new AtomicReference<>();

    private FlywheelBlocks() {
    }

    @ExportToBlocks(
            tooltip = "Start holding a flywheel RPM and continue to the next block. Use 0 to stop.",
            comment = "Call after wait for start. The speed stays selected while other blocks run.",
            parameterLabels = {"Target RPM"}
    )
    public static void setFlywheelRpm(double rpm) {
        Session session = getSession(rpm != 0, true);
        if (session != null) {
            session.setRpm(rpm);
        }
    }

    @ExportToBlocks(
            tooltip = "Hold the launcher RPM. Pause drive if measured speed exceeds the allowed extra RPM.",
            comment = "Call after wait for start. The target stays active as other blocks run. Target RPM 0 stops.",
            parameterLabels = {"Target RPM", "Allowed Extra RPM"}
    )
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

    @ExportToBlocks(
            tooltip = "Toggle a preset RPM on a new button press. The stop input turns the wheel off.",
            comment = "Place this in the active TeleOp loop. Connect the toggle and stop gamepad buttons.",
            parameterLabels = {"Preset RPM", "Toggle pressed", "Stop pressed"}
    )
    public static void updateFlywheelToggle(double rpm, boolean togglePressed, boolean stopPressed) {
        Session session = getSession(true, true);
        if (session != null) {
            session.updateToggle(rpm, togglePressed, stopPressed);
        }
    }

    @ExportToBlocks(tooltip = "Report whether the wheel is settled at its target RPM.")
    public static boolean flywheelReady() {
        Session session = getSession(false, false);
        return session != null && session.ready();
    }

    @ExportToBlocks(
            tooltip = "Wait for the current RPM target. Return false and stop the wheel on timeout.",
            comment = "Set a target with holdFlywheelRpm or setFlywheelRpm before calling this block.",
            parameterLabels = {"Timeout (seconds)"}
    )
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

    @ExportToBlocks(
            tooltip = "Request one configured feeder cycle. Return true when the request is accepted.",
            comment = "Use one call per button press. Requires settled RPM and a staged ball if a sensor is configured."
    )
    public static boolean tryFeedOneBall() {
        Session session = getSession(false, false);
        return session != null && session.requestFeed();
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
        Session next = new Session(owner, withFeeder);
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
        private final FlywheelShooter shooter;
        private final FlywheelToggle toggle = new FlywheelToggle();
        private final ScheduledExecutorService monitor = Executors.newSingleThreadScheduledExecutor(task -> {
            Thread thread = new Thread(task, "FTC Blocks flywheel");
            thread.setDaemon(true);
            return thread;
        });
        private double requestedRpm;
        volatile boolean closed;

        Session(LinearOpMode owner, boolean withFeeder) {
            this.owner = owner;
            shooter = FlywheelShooter.open(owner.hardwareMap, withFeeder);
        }

        synchronized void startMonitor() {
            if (!closed) {
                // The Hub regulates speed. This timer services ramps, readiness and faults between Blocks calls.
                monitor.scheduleWithFixedDelay(this::poll, 0, 25, TimeUnit.MILLISECONDS);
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

        synchronized void updateToggle(double rpm, boolean pressed, boolean stopPressed) {
            if (usable()) {
                applyRpm(toggle.update(pressed, stopPressed) ? rpm : 0, Double.POSITIVE_INFINITY);
            }
        }

        private void applyRpm(double rpm, double extraRpm) {
            boolean marginChanged = shooter.setOverspeedMargin(extraRpm);
            if (rpm != requestedRpm || marginChanged) {
                requestedRpm = rpm;
                shooter.update(seconds(), requestedRpm, true, false);
            }
            shooter.show(owner.telemetry);
        }

        synchronized boolean ready() {
            return usable() && shooter.rpmReady();
        }

        synchronized boolean waiting() {
            return usable() && shooter.validRpm(requestedRpm) && !shooter.faulted();
        }

        synchronized boolean requestFeed() {
            if (!ready()) {
                return false;
            }
            shooter.update(seconds(), requestedRpm, true, true);
            shooter.show(owner.telemetry);
            return shooter.feeding();
        }

        private boolean usable() {
            return !closed && owner.isStarted() && !owner.isStopRequested();
        }

        private synchronized void poll() {
            if (!usable()) {
                close();
                return;
            }
            if (requestedRpm != 0 && !shooter.faulted()) {
                try {
                    shooter.update(seconds(), requestedRpm, true, false);
                } catch (RuntimeException failure) {
                    RobotLog.ee(LOG_TAG, failure, "Flywheel update failed");
                    close();
                }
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
