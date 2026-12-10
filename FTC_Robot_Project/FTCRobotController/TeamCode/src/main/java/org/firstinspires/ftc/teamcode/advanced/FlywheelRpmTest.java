package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import org.firstinspires.ftc.teamcode.advanced.FlywheelTrialLog.Kind;
import org.firstinspires.ftc.teamcode.advanced.FlywheelTrialLog.Outcome;
import org.firstinspires.ftc.teamcode.advanced.FlywheelTrialLog.Result;
import org.firstinspires.ftc.teamcode.advanced.FlywheelTrialLog.Score;
import org.firstinspires.ftc.teamcode.advanced.FlywheelTrialLog.Trial;

import java.util.ArrayDeque;
import java.util.Deque;

@TeleOp(name = "Advanced - Flywheel RPM Test", group = "Advanced")
@SuppressWarnings("unused") // The FTC SDK discovers this OpMode from its annotation.
public final class FlywheelRpmTest extends LinearOpMode {
    private static final double DISTANCE_STEP_INCHES = 1;
    private static final double DISTANCE_REPEAT_DELAY_SECONDS = 0.35;
    private static final double DISTANCE_REPEAT_INTERVAL_SECONDS = 0.10;
    private static final double TOLERANCE_STEP_RPM = 10;
    private static final double RPM_REPEAT_DELAY_SECONDS = 0.35;
    private static final double RPM_REPEAT_INTERVAL_SECONDS = 0.06;

    private Trial spin;
    private double firstBandSeconds = Double.NaN;
    private String oneSecondReading = "Waiting for trial";
    private String startupResult = "Waiting for trial";
    private Trial shot;
    private Trial manualShot;
    private double manualDipSince = Double.NaN;
    private final FlywheelBurst burst = new FlywheelBurst();
    private final Deque<Trial> unscored = new ArrayDeque<>();

    @Override
    public void runOpMode() throws InterruptedException {
        FlywheelShooter shooter = FlywheelShooter.open(hardwareMap, true);
        try (FlywheelTrialLog log = new FlywheelTrialLog(AppUtil.ROBOT_DATA_DIR)) {
            Result finish = Result.ERROR;
            try {
                telemetry.setMsTransmissionInterval(100);
                shooter.configureCompetitionHold();
                if (shooter.velocityPidf() != null) telemetry.addData("Velocity PIDF", shooter.velocityPidf());
                showButtons();
                telemetry.addLine("LB released | D-pad up/down RPM | left/right distance 1 in (hold)");
                telemetry.addLine("Stick clicks: left tolerance -10 | right +10 RPM | RB assist");
                telemetry.addData("Feed", shooter.canFeed() ? "Pusher configured" : "Manual feed | B then A before each ball");
                shooter.showShotTelemetry(telemetry, AdvancedSettings.SHOT_RPM);
                telemetry.update();
                waitForStart();
                runTrials(shooter, log);
                finish = Result.STOPPED;
            } finally {
                try {
                    shooter.stop();
                } finally {
                    stopMeasurement(log, finish);
                    saveShot(log);
                    finishManualShot(log, finish);
                    flushUnscored(log);
                }
            }
        }
    }

    private void runTrials(FlywheelShooter shooter, FlywheelTrialLog log) {
        double step = positiveOr(AdvancedSettings.RPM_TEST_STEP, 25);
        double maxRpm = positiveOr(AdvancedSettings.MAX_WHEEL_RPM, 0);
        double minRpm = Math.min(step, maxRpm);
        double rpm = Math.max(minRpm, Math.min(maxRpm, positiveOr(AdvancedSettings.SHOT_RPM, step)));
        double distance = positiveOr(AdvancedSettings.RPM_TEST_DISTANCE_INCHES, 48);
        double tolerance = positiveOr(AdvancedSettings.RPM_TOLERANCE, 30);
        double ramp = 0; // Competition hold applies its velocity request immediately.
        double nextRpmRepeat = Double.POSITIVE_INFINITY;
        double nextDistanceRepeat = Double.POSITIVE_INFINITY;
        boolean releasedSinceStart = false;
        boolean previouslyPowered = false;
        Gamepad pad = gamepad1;
        pad.resetEdgeDetection();

        while (opModeIsActive() && !pad.back) {
            double now = System.nanoTime() * 1e-9;
            boolean hold = pad.left_bumper;
            boolean up = pad.dpadUpWasPressed();
            boolean down = pad.dpadDownWasPressed();
            int heldRpmDirection = Boolean.compare(pad.dpad_up, pad.dpad_down);
            boolean left = pad.dpadLeftWasPressed();
            boolean right = pad.dpadRightWasPressed();
            int heldDistanceDirection = Boolean.compare(pad.dpad_right, pad.dpad_left);
            boolean decreaseTolerance = pad.leftStickButtonWasPressed();
            boolean increaseTolerance = pad.rightStickButtonWasPressed();
            boolean changeAssist = pad.rightBumperWasPressed();
            boolean feed = pad.aWasPressed();
            boolean triple = pad.bWasPressed();
            boolean hit = pad.xWasPressed();
            boolean miss = pad.yWasPressed();
            Outcome mark = hit == miss ? null : (hit ? Outcome.HIT : Outcome.MISS);
            if (mark != null && !unscored.isEmpty()) {
                Trial scored = unscored.removeFirst();
                scored.outcome = mark;
                log.record(scored);
                mark = null;
            }
            Outcome manualMark = shot == null ? mark : null;

            if (shot != null && shot.outcome == null) {
                shot.outcome = mark;
            }
            if (hold || heldRpmDirection == 0) {
                nextRpmRepeat = Double.POSITIVE_INFINITY;
            }
            if (hold || heldDistanceDirection == 0) {
                nextDistanceRepeat = Double.POSITIVE_INFINITY;
            }
            if (!hold) {
                releasedSinceStart = true;
                boolean newRpmPress = up != down;
                if (newRpmPress || now >= nextRpmRepeat) {
                    int direction = newRpmPress ? (up ? 1 : -1) : heldRpmDirection;
                    rpm = Math.max(minRpm, Math.min(maxRpm, rpm + direction * step));
                    if (heldRpmDirection != 0) {
                        nextRpmRepeat = now + (newRpmPress ? RPM_REPEAT_DELAY_SECONDS : RPM_REPEAT_INTERVAL_SECONDS);
                    }
                }
                boolean newDistancePress = left != right;
                if (newDistancePress || now >= nextDistanceRepeat) {
                    int direction = newDistancePress ? (right ? 1 : -1) : heldDistanceDirection;
                    distance = Math.max(0, distance + direction * DISTANCE_STEP_INCHES);
                    if (heldDistanceDirection != 0) {
                        nextDistanceRepeat = now + (newDistancePress
                                ? DISTANCE_REPEAT_DELAY_SECONDS : DISTANCE_REPEAT_INTERVAL_SECONDS);
                    }
                }
                // Keep adjustments in 10 RPM steps within the existing 10% readiness limit.
                double maxTolerance = Math.max(TOLERANCE_STEP_RPM,
                        Math.floor(0.10 * rpm / TOLERANCE_STEP_RPM) * TOLERANCE_STEP_RPM);
                int toleranceDirection = Boolean.compare(increaseTolerance, decreaseTolerance);
                tolerance = Math.max(TOLERANCE_STEP_RPM,
                        Math.min(maxTolerance, tolerance + toleranceDirection * TOLERANCE_STEP_RPM));
                shooter.setToleranceRpm(tolerance);
                if (changeAssist) {
                    shooter.setRecoveryAssist(!shooter.recoveryAssistEnabled());
                }
            }

            boolean powered = releasedSinceStart && hold && shooter.validRpm(rpm);
            if (powered && !previouslyPowered) {
                finishManualShot(log, Result.RELEASED);
                flushUnscored(log);
                spin = new Trial(Kind.SPIN_UP, distance, rpm, ramp, now, shooter.pulses());
                firstBandSeconds = Double.NaN;
                oneSecondReading = "Sampling";
                startupResult = "Measuring";
                spin.captureSettings(shooter);
            } else if (!powered && previouslyPowered) {
                burst.cancel("released LB");
                shooter.stop();
                stopMeasurement(log, Result.RELEASED);
            }
            previouslyPowered = powered;
            boolean wasBurstActive = burst.active();
            burst.check(now);
            if (wasBurstActive && !burst.active()) {
                stopMeasurement(log, Result.STOPPED);
            }
            if (triple && powered && !burst.active() && (shot == null || shot.result != null)) {
                saveShot(log);
                finishManualShot(log, Result.RECORDED);
                flushUnscored(log);
                burst.start(now);
            }

            boolean wasFeeding = shooter.feeding();
            boolean automatic = burst.canRequest(now) && shooter.canFeed();
            boolean request = powered && (feed || automatic) && spin == null && (shot == null || shot.result != null);
            if (burst.active() && !burst.canRequest(now)) {
                request = false;
            }
            boolean manualRequest = request && !shooter.canFeed() && burst.active() && shooter.rpmReady();
            if (manualRequest) {
                finishManualShot(log, Result.RECORDED);
                manualShot = new Trial(Kind.MANUAL_SHOT, distance, rpm, ramp, now, shooter.pulses());
                prepareShot(manualShot, shooter, now);
                manualShot.sample(shooter);
            }
            shooter.update(now, powered ? rpm : 0, powered, request);

            if (spin != null) {
                spin.sample(shooter);
                double elapsed = now - spin.start;
                if (Double.isNaN(firstBandSeconds)
                        && Math.abs(shooter.actualRpm() - rpm) <= shooter.toleranceRpm(rpm)) {
                    firstBandSeconds = elapsed;
                }
                if (elapsed >= 1 && "Sampling".equals(oneSecondReading)) {
                    oneSecondReading = String.format(java.util.Locale.US,
                            "%.2f s: %.0f actual / %.0f commanded RPM, %.1f V",
                            elapsed, shooter.actualRpm(), shooter.commandRpm(), shooter.batteryVolts());
                }
                if (shooter.faulted()) {
                    finishSpin(log, Result.RPM_FAULT);
                } else if (Double.isFinite(shooter.spinUpSeconds())) {
                    spin.readyRpm = shooter.actualRpm();
                    spin.spinUpSeconds = shooter.spinUpSeconds();
                    finishSpin(log, Result.READY);
                }
            }
            if (request && !wasFeeding && shooter.feeding()) {
                saveShot(log);
                finishManualShot(log, Result.RECORDED);
                shot = new Trial(Kind.SHOT, distance, rpm, ramp, now, shooter.pulses());
                prepareShot(shot, shooter, now);
            }
            updateShot(shooter, log, now);
            if (shot != null && shot.outcome != null) {
                saveShot(log);
            }
            if (shot == null && (!burst.active() || manualShot != null)) {
                updateManualShot(shooter, log, now, distance, rpm, ramp, powered, manualMark);
            }
            if (shooter.faulted()) {
                burst.cancel("RPM fault");
            }

            shooter.showShotTelemetry(telemetry, rpm);
            telemetry.addData("Startup sample", oneSecondReading);
            telemetry.addData("Startup result", startupResult);
            telemetry.addData("Distance", "%.0f in", distance);
            telemetry.addData("Test", "%s | assist %s", burst.status(), shooter.recoveryAssistEnabled() ? "ON" : "OFF");
            if (!shooter.faulted() && !shooter.validRpm(rpm)) {
                telemetry.addData("Flywheel", shooter.status());
            }
            showTrials(log, distance, rpm);
            telemetry.update();
            sleep(20);
        }
    }

    private void prepareShot(Trial trial, FlywheelShooter shooter, double now) {
        trial.readyRpm = shooter.actualRpm();
        trial.spinUpSeconds = shooter.spinUpSeconds();
        trial.captureSettings(shooter);
        if (burst.active()) {
            trial.burstId = burst.id();
            trial.burstShot = burst.nextShot();
            burst.accepted(now);
        }
    }

    private void updateManualShot(FlywheelShooter shooter, FlywheelTrialLog log, double now,
                                  double distance, double rpm, double ramp, boolean powered, Outcome mark) {
        boolean ready = shooter.rpmReady();
        if (manualShot == null) {
            if (!powered || !ready) {
                return;
            }
            manualShot = new Trial(Kind.MANUAL_SHOT, distance, rpm, ramp, now, shooter.pulses());
            manualShot.readyRpm = shooter.actualRpm();
            manualShot.spinUpSeconds = shooter.spinUpSeconds();
            manualShot.captureSettings(shooter);
        }
        if (powered) {
            manualShot.sample(shooter);
            if (ready && Double.isFinite(manualDipSince)) {
                manualShot.recoverySeconds = now - manualDipSince;
                manualDipSince = Double.NaN;
            } else if (!ready && !Double.isFinite(manualDipSince) && shooter.actualRpm() < manualShot.target) {
                manualDipSince = now;
            }
        }
        if (manualShot.outcome == null) {
            manualShot.outcome = mark;
        }
        if (manualShot.burstId > 0 && ready && Double.isFinite(manualShot.recoverySeconds)) {
            burst.recovered(now);
            finishManualShot(log, Result.RECOVERED);
            return;
        }
        if (manualShot.outcome != null && (ready || !powered || shooter.faulted())) {
            boolean interrupted = !powered && Double.isFinite(manualDipSince);
            Result result = shooter.faulted() ? Result.RPM_FAULT : interrupted ? Result.RELEASED : Result.RECORDED;
            if (manualShot.burstId > 0 && ready) {
                burst.recovered(now);
            }
            finishManualShot(log, result);
        }
    }

    private void finishManualShot(FlywheelTrialLog log, Result result) {
        if (manualShot != null && (manualShot.outcome != null || manualShot.burstId > 0)) {
            manualShot.result = result;
            recordOrQueue(log, manualShot);
        }
        manualShot = null;
        manualDipSince = Double.NaN;
    }

    private void updateShot(FlywheelShooter shooter, FlywheelTrialLog log, double now) {
        if (shot == null || shot.result != null) {
            return;
        }
        shot.sample(shooter);
        if (shooter.faulted()) {
            shot.result = Result.RPM_FAULT;
        } else if (!shooter.feeding() && !shot.pulseComplete) {
            shot.result = Result.FEED_INTERRUPTED;
        } else if (shooter.rpmReady()) {
            shot.recoverySeconds = now - shot.start;
            shot.result = Result.RECOVERED;
            if (shot.burstId > 0) {
                burst.recovered(now);
            }
        }
        if (shot.result != null && shot.burstId > 0) {
            if (shot.result != Result.RECOVERED) {
                burst.cancel("feed interrupted");
            }
            saveShot(log);
            return;
        }
        if (shot.result != null && (!shot.pulseComplete || shot.outcome != null)) {
            saveShot(log);
        }
    }

    private void stopMeasurement(FlywheelTrialLog log, Result result) {
        if (spin != null) {
            finishSpin(log, result);
        }
        if (shot != null && shot.result == null) {
            shot.result = result;
            if (!shot.pulseComplete || shot.outcome != null) {
                saveShot(log);
            }
        }
        if (manualShot != null && manualShot.burstId > 0) {
            finishManualShot(log, result);
        }
    }

    private static String secondsText(double value) {
        return Double.isFinite(value) ? String.format(java.util.Locale.US, "%.2f s", value) : "unreached";
    }

    private void finishSpin(FlywheelTrialLog log, Result result) {
        startupResult = String.format(java.util.Locale.US, "%s | first band %s | READY %s | peak %.0f RPM",
                    result, secondsText(firstBandSeconds), secondsText(spin.spinUpSeconds), spin.peakRpm);
            if ("Sampling".equals(oneSecondReading)) oneSecondReading = "Trial ended before 1 s";
            spin.result = result;
        log.record(spin);
        spin = null;
    }

    private void saveShot(FlywheelTrialLog log) {
        if (shot != null && shot.result != null) {
            recordOrQueue(log, shot);
            shot = null;
        }
    }

    private void recordOrQueue(FlywheelTrialLog log, Trial trial) {
        if (trial.outcome == null && trial.burstId > 0) {
            unscored.addLast(trial);
        } else {
            log.record(trial);
        }
    }

    private void flushUnscored(FlywheelTrialLog log) {
        while (!unscored.isEmpty()) {
            log.record(unscored.removeFirst());
        }
    }

    private void showButtons() {
        telemetry.addLine("LB spin | A shot | B triple | X hit/Y miss | BACK exit");
    }

    private void showTrials(FlywheelTrialLog log, double distance, double rpm) {
        telemetry.addData("Log", log.status());
        Trial pending = unscored.peekFirst();
        if (pending != null) {
            telemetry.addData("Score", "Shot %d | X hit / Y miss", pending.burstShot);
        } else if (shot != null) {
            String outcome = shot.outcome == null ? "X hit / Y miss" : shot.outcome.name();
            telemetry.addData("Latest shot", "%s | %s", shot.result == null ? "Measuring" : shot.result, outcome);
        } else if (manualShot != null && manualShot.burstId > 0) {
            telemetry.addData("Shot", "%d/3 | feed one ball", manualShot.burstShot);
        }
        Score selected = log.score(distance, rpm);
        if (selected != null) {
            telemetry.addData("At this RPM", "%d/%d hits", selected.hits, selected.shots);
        }
    }

    private static double positiveOr(double value, double fallback) {
        return Double.isFinite(value) && value > 0 ? value : fallback;
    }
}
