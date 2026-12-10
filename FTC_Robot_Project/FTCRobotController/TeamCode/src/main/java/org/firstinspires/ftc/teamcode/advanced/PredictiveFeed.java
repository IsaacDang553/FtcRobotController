package org.firstinspires.ftc.teamcode.advanced;

import java.util.Locale;

/** Adaptive forward feed. Raw RPM enforces the limits, while forecasts select the feed rate. */
final class PredictiveFeed {
    private static final double MIN_CRUISE = .62;
    private static final double CRUISE_GAIN_PER_SECOND = .12;
    private Object source;
    private double target, tolerance, settle;
    private double lastSample = Double.NaN, trendAt = Double.NaN;
    private double trendRpm, trendCommand, slope, tau = .08, bias;
    private int fallingSamples;
    private boolean armed;
    private double cruise = 1, fraction;
    private double dipSince = Double.NaN, lowRpm, lowAt, firstReturn, nearCenterSince;
    private double eta = Double.NaN, entryEta;
    private double lastLow = Double.NaN, lastDuration, lastEntryEta;
    private String lastPause;
    private String reason = "Waiting for initial steady RPM";

    double update(double now, RpmGuard.Sample sample, boolean strictReady) {
        if (!sample.held || sample.source == null) {
            reset();
            reason = sample.reason;
            return 0;
        }
        if (!Double.isFinite(now) || !Double.isFinite(sample.sampledAt)
                || sample.sampledAt > now || now - sample.sampledAt > RpmGuard.MAX_SAMPLE_GAP
                || !Double.isFinite(sample.actual) || !positive(sample.target)
                || !positive(sample.tolerance) || !positive(sample.settle) || !positive(sample.command)) {
            reset();
            reason = "RPM feedback unavailable or stale";
            return 0;
        }
        double horizon = AdvancedSettings.TRANSFER_PREDICTION_SECONDS;
        double budget = AdvancedSettings.TRANSFER_MAX_DIP_SECONDS;
        double multiple = AdvancedSettings.TRANSFER_DIP_TOLERANCES;
        if (!(horizon >= .02 && horizon <= .20 && budget >= .02 && budget <= .20
                && multiple >= 1 && multiple <= 6)) {
            reset();
            reason = "Invalid predictive transfer settings";
            return 0;
        }
        if (sample.source != source || sample.target != target
                || sample.tolerance != tolerance || sample.settle != settle) {
            reset();
            source = sample.source;
            target = sample.target;
            tolerance = sample.tolerance;
            settle = sample.settle;
        }
        double dt = Double.isNaN(lastSample) ? 0 : sample.sampledAt - lastSample;
        if (dt < 0 || dt > RpmGuard.MAX_SAMPLE_GAP) {
            reset();
            reason = "RPM feedback gap. Waiting for steady RPM";
            return 0;
        }
        lastSample = sample.sampledAt;
        observe(sample);
        if (!armed) {
            if (!strictReady) return 0;
            armed = true;
            fraction = cruise;
            fallingSamples = 0;
        }

        if (sample.actual > target + tolerance) {
            return pause("Overspeed; waiting for steady RPM", false);
        }
        if (sample.actual >= target - tolerance) {
            return inBand(sample, strictReady, dt, budget);
        }
        double limit = Math.min(multiple * tolerance, .15 * target);
        boolean newDip = Double.isNaN(dipSince);
        if (newDip) {
            dipSince = lowAt = sample.sampledAt;
            lowRpm = sample.actual;
            entryEta = Double.NaN;
            fallingSamples = 0;
        } else if (sample.actual < lowRpm) {
            lowRpm = sample.actual;
            lowAt = sample.sampledAt;
        }
        firstReturn = nearCenterSince = Double.NaN;
        if (sample.actual < target - limit) return pause("Deep RPM drop", true);
        double elapsed = now - dipSince;
        if (elapsed >= budget) return pause("Recovery window ended", true);
        if (fallingSamples >= 2) return pause("RPM is still falling", true);

        double rise = sample.actual - lowRpm;
        boolean rising = rise >= Math.max(5, .10 * tolerance) && sample.sampledAt - lowAt >= .010;
        if (elapsed >= Math.min(.06, .6 * budget) && !rising) return pause("No measured recovery", true);
        eta = recoveryTime(sample, rising);
        if (newDip) entryEta = eta;
        if (!Double.isFinite(eta) || eta > Math.min(horizon, budget - elapsed)) {
            return pause("Recovery predicted too late", true);
        }
        double reserve = (sample.actual - (target - limit)) / Math.max(1, limit - tolerance);
        fraction = Math.min(fraction, .45 + .25 * unit(reserve));
        reason = "Predicting recovery";
        return fraction;
    }

    private void observe(RpmGuard.Sample sample) {
        if (!Double.isNaN(trendAt)) {
            double dt = sample.sampledAt - trendAt;
            if (dt < .010) return;
            double rise = sample.actual - trendRpm;
            double rawSlope = rise / dt;
            slope += dt / (.04 + dt) * (rawSlope - slope);
            fallingSamples = rawSlope < -Math.max(700, .35 * target) ? fallingSamples + 1 : 0;

            // Identify a first-order time constant only under an approximately constant command.
            double before = trendCommand - bias - trendRpm;
            if (Math.abs(sample.command - trendCommand) <= 20 && before > tolerance && rise >= 5 && rise < before) {
                double fitted = -dt / Math.log1p(-rise / before);
                if (fitted >= .04 && fitted <= .30) tau += dt / (.12 + dt) * (fitted - tau);
            }
            if (sample.ready && Math.abs(slope) < Math.max(100, .1 * target)) {
                double offset = sample.command - sample.actual;
                if (Math.abs(offset) <= .20 * target) bias += dt / (.15 + dt) * (offset - bias);
            }
        }
        trendAt = sample.sampledAt;
        trendRpm = sample.actual;
        trendCommand = sample.command;
    }

    private double recoveryTime(RpmGuard.Sample sample, boolean rising) {
        double deficit = target - tolerance - sample.actual;
        double margin = sample.command - bias - (target - tolerance);
        double modelTime = margin > 0 ? tau * Math.log1p(deficit / margin) : Double.POSITIVE_INFINITY;
        if (!rising) return modelTime;

        // Measure THIS rebound from its trough. A filtered slope can still point down after impact.
        double measuredTime = deficit * (sample.sampledAt - lowAt) / (sample.actual - lowRpm);
        // Give measured progress the larger weight; a large command alone cannot promise fast recovery.
        return Double.isFinite(modelTime)
                ? (2 * measuredTime + Math.min(modelTime, 2 * measuredTime)) / 3 : measuredTime;
    }

    private double inBand(RpmGuard.Sample sample, boolean strictReady, double dt, double budget) {
        fallingSamples = 0;
        eta = Double.NaN;
        if (!Double.isNaN(dipSince)) {
            if (Double.isNaN(firstReturn)) firstReturn = sample.sampledAt;
            if (sample.actual < target - .5 * tolerance) nearCenterSince = Double.NaN;
            else if (Double.isNaN(nearCenterSince)) nearCenterSince = sample.sampledAt;
            if (strictReady || sample.sampledAt - nearCenterSince >= .020) {
                double duration = firstReturn - dipSince;
                rememberDip(duration, null);
                // Quick rebounds keep their pace. Long rebounds reduce the next approach load.
                double pressure = unit((duration / budget - .45) / .55);
                cruise = Math.max(MIN_CRUISE, cruise * (1 - .12 * pressure));
            }
        } else if (strictReady && sample.actual >= target - .5 * tolerance) {
            cruise = Math.min(1, cruise + dt * CRUISE_GAIN_PER_SECOND);
        }
        double projected = sample.actual + .04 * Math.min(0, slope);
        double reserve = unit((projected - (target - tolerance)) / tolerance);
        double desired = Math.min(cruise, .50 + .50 * reserve);
        fraction = Math.min(desired, fraction + 8 * dt);
        reason = fraction < .99 ? "Feeding at reduced power" : "Feeding in selected RPM band";
        return fraction;
    }

    private double pause(String why, boolean reduceCruise) {
        if (reduceCruise) cruise = Math.max(MIN_CRUISE, .85 * cruise);
        if (!Double.isNaN(dipSince)) rememberDip(Double.NaN, why);
        armed = false;
        fraction = 0;
        eta = Double.NaN;
        fallingSamples = 0;
        reason = why + ". Waiting for steady RPM";
        return 0;
    }

    private void rememberDip(double duration, String why) {
        lastLow = lowRpm;
        lastDuration = duration;
        lastEntryEta = entryEta;
        lastPause = why;
        dipSince = Double.NaN;
    }

    /** Formatted on demand, outside the control calculation. */
    String reason() {
        String current = Double.isFinite(eta)
                ? String.format(Locale.US, "Predicting recovery in %.0f ms", 1000 * eta) : reason;
        return current + lastDipSummary();
    }

    String lastDipSummary() {
        if (!Double.isFinite(lastLow)) return "";
        String result = lastPause == null
                ? String.format(Locale.US, "%.0f ms back to band", 1000 * lastDuration) : lastPause;
        String forecast = Double.isFinite(lastEntryEta)
                ? String.format(Locale.US, ", estimated %.0f ms at entry", 1000 * lastEntryEta) : "";
        return String.format(Locale.US, " | pace %.0f%% | last dip %.0f RPM, %s%s",
                cruise * 100, lastLow, result, forecast);
    }

    void reset() {
        source = null;
        lastSample = trendAt = dipSince = eta = lastLow = Double.NaN;
        slope = bias = fraction = 0;
        tau = .08;
        cruise = 1;
        armed = false;
        fallingSamples = 0;
        reason = "Waiting for initial steady RPM";
    }

    private static double unit(double x) { return Math.max(0, Math.min(1, x)); }
    private static boolean positive(double x) { return Double.isFinite(x) && x > 0; }
}
