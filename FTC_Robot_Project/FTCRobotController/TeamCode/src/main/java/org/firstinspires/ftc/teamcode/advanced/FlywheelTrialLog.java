package org.firstinspires.ftc.teamcode.advanced;

import java.io.BufferedReader;
import java.io.BufferedWriter;
import java.io.File;
import java.io.FileReader;
import java.io.FileWriter;
import java.io.IOException;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.UUID;

/** Appends one row per spin-up or shot. */
final class FlywheelTrialLog implements AutoCloseable {
    static final String FILE_NAME = "FlywheelTuning.csv";
    private static final String HEADER = "session,trial,epoch_ms,kind,distance_in,target_rpm,"
            + "ramp_rpm_per_s,result,shot_outcome,feed_pulse_completed,ready_rpm,"
            + "peak_measured_rpm,lowest_after_feed_rpm,rpm_drop,spin_up_s,recovery_s,peak_amps,min_battery_v,"
            + "flywheel_direction";

    enum Kind { SPIN_UP, SHOT, MANUAL_SHOT }
    enum Result { READY, RECOVERED, RECORDED, RELEASED, STOPPED, RPM_FAULT, FEED_INTERRUPTED, ERROR }
    enum Outcome { HIT, MISS }

    static final class Trial {
        final Kind kind;
        final double distance;
        final double target;
        final double ramp;
        final double start;
        final long epochMillis = System.currentTimeMillis();
        final int startingPulseCount;

        Result result;
        Outcome outcome;
        boolean pulseComplete;
        double readyRpm = Double.NaN;
        double peakRpm = Double.NaN;
        double lowestRpm = Double.NaN;
        double spinUpSeconds = Double.NaN;
        double recoverySeconds = Double.NaN;
        double peakAmps = Double.NaN;
        double minVolts = Double.NaN;

        Trial(Kind kind, double distance, double target, double ramp, double start, int startingPulseCount) {
            this.kind = kind;
            this.distance = distance;
            this.target = target;
            this.ramp = ramp;
            this.start = start;
            this.startingPulseCount = startingPulseCount;
        }

        void sample(FlywheelShooter shooter) {
            double rpm = shooter.actualRpm();
            if (Double.isFinite(rpm)) {
                peakRpm = Double.isNaN(peakRpm) ? rpm : Math.max(peakRpm, rpm);
                if (kind != Kind.SPIN_UP) {
                    lowestRpm = Double.isNaN(lowestRpm) ? rpm : Math.min(lowestRpm, rpm);
                }
            }
            double amps = shooter.currentAmps();
            if (Double.isFinite(amps) && amps >= 0) {
                peakAmps = Double.isNaN(peakAmps) ? amps : Math.max(peakAmps, amps);
            }
            double volts = shooter.batteryVolts();
            if (Double.isFinite(volts) && volts > 0) {
                minVolts = Double.isNaN(minVolts) ? volts : Math.min(minVolts, volts);
            }
            if (kind == Kind.SHOT) {
                pulseComplete = shooter.pulses() > startingPulseCount;
            }
        }
    }

    static final class Score {
        final double distance;
        final double rpm;
        int hits;
        int shots;

        Score(double distance, double rpm) {
            this.distance = distance;
            this.rpm = rpm;
        }
    }

    private final String session = UUID.randomUUID().toString();
    private final String direction = AdvancedSettings.FLYWHEEL_DIRECTION.name();
    private final List<Score> scores = new ArrayList<>();
    private BufferedWriter writer;
    private int trials;
    private int saved;
    private String status = FILE_NAME;

    FlywheelTrialLog(File directory) {
        try {
            if (!directory.isDirectory() && !directory.mkdirs() && !directory.isDirectory()) {
                throw new IOException("Cannot create log directory");
            }
            File path = new File(directory, FILE_NAME);
            boolean hasRows = path.length() > 0;
            boolean append = false;
            if (hasRows) {
                try (BufferedReader existing = new BufferedReader(new FileReader(path))) {
                    append = HEADER.equals(existing.readLine());
                }
            }
            // Begin a fresh tuning log for data collected before direction was recorded.
            writer = new BufferedWriter(new FileWriter(path, append));
            if (!append) {
                writer.write(HEADER);
                writer.newLine();
                writer.flush();
                if (hasRows) {
                    status = FILE_NAME + " reset";
                }
            }
        } catch (IOException | SecurityException failure) {
            logError();
        }
    }

    void record(Trial trial) {
        trials++;
        boolean scoredShot = trial.kind == Kind.MANUAL_SHOT || (trial.kind == Kind.SHOT && trial.pulseComplete);
        if (scoredShot && trial.outcome != null) {
            Score score = score(trial.distance, trial.target);
            if (score == null) {
                score = new Score(trial.distance, trial.target);
                scores.add(score);
            }
            score.shots++;
            if (trial.outcome == Outcome.HIT) {
                score.hits++;
            }
        }
        if (writer == null) {
            return;
        }

        String outcome = trial.kind == Kind.SPIN_UP ? ""
                : trial.outcome == null ? "UNSCORED" : trial.outcome.name();
        String pulseComplete = trial.kind == Kind.SHOT ? Boolean.toString(trial.pulseComplete) : "";
        try {
            writer.write(session + "," + trials + "," + trial.epochMillis + "," + trial.kind.name()
                    + "," + number(trial.distance) + "," + number(trial.target) + "," + number(trial.ramp)
                    + "," + trial.result.name() + "," + outcome + "," + pulseComplete + "," + number(trial.readyRpm)
                    + "," + number(trial.peakRpm) + "," + number(trial.lowestRpm)
                    + "," + number(trial.readyRpm - trial.lowestRpm)
                    + "," + number(trial.spinUpSeconds) + "," + number(trial.recoverySeconds)
                    + "," + number(trial.peakAmps) + "," + number(trial.minVolts) + "," + direction);
            writer.newLine();
            writer.flush();
            saved++;
        } catch (IOException failure) {
            logError();
        }
    }

    Score score(double distance, double rpm) {
        for (Score score : scores) {
            if (score.distance == distance && score.rpm == rpm) {
                return score;
            }
        }
        return null;
    }

    Score best(double distance) {
        Score best = null;
        for (Score score : scores) {
            if (score.distance != distance || score.shots < 3) {
                continue;
            }
            double rate = (double) score.hits / score.shots;
            double bestRate = best == null ? -1 : (double) best.hits / best.shots;
            if (rate > bestRate || rate == bestRate && score.shots > best.shots) {
                best = score;
            }
        }
        return best;
    }

    String status() {
        return status + " | " + saved + "/" + trials + " saved";
    }

    private static String number(double value) {
        return Double.isFinite(value) ? String.format(Locale.US, "%.3f", value) : "";
    }

    private void logError() {
        status = "CSV unavailable";
        close();
    }

    @Override
    public void close() {
        if (writer != null) {
            try {
                writer.close();
            } catch (IOException failure) {
                status = "CSV close failed";
            } finally {
                writer = null;
            }
        }
    }
}
