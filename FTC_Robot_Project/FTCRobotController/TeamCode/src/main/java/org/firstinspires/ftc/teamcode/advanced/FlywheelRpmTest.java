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

@TeleOp(name = "Advanced - Flywheel RPM Test", group = "Advanced")
public final class FlywheelRpmTest extends LinearOpMode {
    private static final double DISTANCE_STEP_INCHES = 6;
    private static final double RPM_REPEAT_DELAY_SECONDS = 0.35;
    private static final double RPM_REPEAT_INTERVAL_SECONDS = 0.06;

    private Trial spin;
    private Trial shot;
    private Trial manualShot;
    private double manualDipSince = Double.NaN;

    @Override
    public void runOpMode() throws InterruptedException {
        FlywheelShooter shooter = FlywheelShooter.open(hardwareMap, true);
        try (FlywheelTrialLog log = new FlywheelTrialLog(AppUtil.ROBOT_DATA_DIR)) {
            Result finish = Result.ERROR;
            try {
                telemetry.setMsTransmissionInterval(100);
                showButtons(shooter);
                shooter.show(telemetry);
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
        double standardRamp = AdvancedSettings.FLYWHEEL_RAMP_RPM_PER_SECOND;
        double ramp = standardRamp;
        double nextRpmRepeat = Double.POSITIVE_INFINITY;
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
            boolean changeRamp = pad.rightBumperWasPressed();
            boolean feed = pad.aWasPressed();
            boolean hit = pad.xWasPressed();
            boolean miss = pad.yWasPressed();
            Outcome mark = hit == miss ? null : (hit ? Outcome.HIT : Outcome.MISS);
            Outcome manualMark = shot == null ? mark : null;

            if (shot != null && shot.outcome == null) {
                shot.outcome = mark;
            }
            if (hold || heldRpmDirection == 0) {
                nextRpmRepeat = Double.POSITIVE_INFINITY;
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
                if (left != right) {
                    distance = Math.max(0, distance + (right ? DISTANCE_STEP_INCHES : -DISTANCE_STEP_INCHES));
                }
                if (changeRamp && standardRamp > 0) {
                    ramp = ramp == standardRamp ? standardRamp / 2 : standardRamp;
                    shooter.setRampRate(ramp);
                }
            }

            boolean powered = releasedSinceStart && hold && shooter.validRpm(rpm);
            if (powered && !previouslyPowered) {
                finishManualShot(log, Result.RELEASED);
                spin = new Trial(Kind.SPIN_UP, distance, rpm, ramp, now, shooter.pulses());
            } else if (!powered && previouslyPowered) {
                shooter.stop();
                stopMeasurement(log, Result.RELEASED);
            }
            previouslyPowered = powered;

            boolean wasFeeding = shooter.feeding();
            boolean request = powered && feed && spin == null && (shot == null || shot.result != null);
            shooter.update(now, powered ? rpm : 0, powered, request);

            if (spin != null) {
                spin.sample(shooter);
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
                shot.readyRpm = shooter.actualRpm();
                shot.spinUpSeconds = shooter.spinUpSeconds();
            }
            updateShot(shooter, log, now);
            if (shot != null && shot.outcome != null) {
                saveShot(log);
            }
            if (shot == null) {
                updateManualShot(shooter, log, now, distance, rpm, ramp, powered, manualMark);
            }

            showButtons(shooter);
            telemetry.addData("Selected RPM / distance", "%.0f / %.1f in", rpm, distance);
            telemetry.addData("Ramp", "%.0f RPM/s", ramp);
            shooter.show(telemetry);
            showTrials(log, distance, rpm);
            telemetry.update();
            sleep(20);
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
        if (manualShot.outcome != null && (ready || !powered || shooter.faulted())) {
            boolean interrupted = !powered && Double.isFinite(manualDipSince);
            Result result = shooter.faulted() ? Result.RPM_FAULT : interrupted ? Result.RELEASED : Result.RECORDED;
            finishManualShot(log, result);
        }
    }

    private void finishManualShot(FlywheelTrialLog log, Result result) {
        if (manualShot != null && manualShot.outcome != null) {
            manualShot.result = result;
            log.record(manualShot);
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
    }

    private void finishSpin(FlywheelTrialLog log, Result result) {
        spin.result = result;
        log.record(spin);
        spin = null;
    }

    private void saveShot(FlywheelTrialLog log) {
        if (shot != null && shot.result != null) {
            log.record(shot);
            shot = null;
        }
    }

    private void showButtons(FlywheelShooter shooter) {
        telemetry.addLine("Hold LB to spin | BACK exits");
        telemetry.addLine("LB released | D-pad up/down RPM (hold to repeat) | left/right distance | RB ramp");
        if (shooter.canFeed()) {
            telemetry.addLine("A feeds once at speed");
        }
        telemetry.addLine("After a shot | X saves a hit | Y saves a miss");
    }

    private void showTrials(FlywheelTrialLog log, double distance, double rpm) {
        telemetry.addData("CSV", log.status());
        if (shot != null) {
            String outcome = shot.outcome == null ? "X hit / Y miss" : shot.outcome.name();
            telemetry.addData("Latest shot", "%s | %s", shot.result == null ? "Measuring" : shot.result, outcome);
        } else if (manualShot != null && manualShot.outcome != null) {
            telemetry.addData("Manual shot", "%s | measuring RPM recovery", manualShot.outcome);
        }
        Score selected = log.score(distance, rpm);
        if (selected != null) {
            telemetry.addData("At this RPM", "%d/%d hits", selected.hits, selected.shots);
        }
        Score best = log.best(distance);
        if (best != null) {
            telemetry.addData("Best at this distance", "%.0f RPM | %d/%d hits", best.rpm, best.hits, best.shots);
        }
    }

    private static double positiveOr(double value, double fallback) {
        return Double.isFinite(value) && value > 0 ? value : fallback;
    }
}
