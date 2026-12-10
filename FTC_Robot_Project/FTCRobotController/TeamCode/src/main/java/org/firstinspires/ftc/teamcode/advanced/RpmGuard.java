package org.firstinspires.ftc.teamcode.advanced;

/** Additional live sampling checks for mechanism control. Never widens the RPM tolerance. */
final class RpmGuard {
    static final double MAX_SAMPLE_GAP = 0.10;
    private static final int MIN_SAMPLES = 5;

    static final class Sample {
        final Object source;
        final double sampledAt, target, actual, tolerance, settle, command;
        final boolean held, ready;
        final String reason;
        Sample(Object source, double sampledAt, double target, double actual, double tolerance,
               double settle, boolean held, boolean ready, String reason) {
            this(source,sampledAt,target,actual,tolerance,settle,held,ready,reason,Double.NaN);
        }
        Sample(Object source, double sampledAt, double target, double actual, double tolerance,
               double settle, boolean held, boolean ready, String reason, double command) {
            this.source = source; this.sampledAt = sampledAt; this.target = target;
            this.actual = actual; this.tolerance = tolerance; this.settle = settle;
            this.held = held; this.ready = ready; this.reason = reason;
            this.command = command;
        }
        static Sample unavailable(double now) {
            return new Sample(null, now, 0, Double.NaN, 0, 0, false, false, "Start a valid RPM hold first");
        }
    }

    private Object source;
    private double target = Double.NaN, tolerance = Double.NaN, settle = Double.NaN;
    private double lastSample = Double.NaN, inBandSince = Double.NaN;
    private int samples;
    private boolean ready;
    private String reason = "Waiting for RPM";

    void update(double now, Sample s) {
        ready = false;
        if (!s.held) { reset(); reason = s.reason; return; }
        if (source != s.source || target != s.target || tolerance != s.tolerance || settle != s.settle) {
            reset(); source = s.source; target = s.target; tolerance = s.tolerance; settle = s.settle;
        }
        if (!Double.isFinite(now) || !Double.isFinite(s.sampledAt)
                || s.sampledAt > now || now - s.sampledAt > MAX_SAMPLE_GAP) {
            reset(); reason = "RPM sample stale"; return;
        }
        if (!Double.isFinite(s.actual) || !Double.isFinite(s.target) || s.target <= 0
                || !Double.isFinite(s.tolerance) || s.tolerance <= 0
                || !Double.isFinite(s.settle) || s.settle <= 0) {
            reset(); reason = "RPM measurement unavailable"; return;
        }
        if (!Double.isNaN(lastSample) && (s.sampledAt < lastSample || s.sampledAt - lastSample > MAX_SAMPLE_GAP)) {
            reset();
        }
        if (Math.abs(s.actual - s.target) > s.tolerance) {
            reset(); lastSample = s.sampledAt; reason = "RPM outside tolerance"; return;
        }
        if (Double.isNaN(inBandSince)) inBandSince = s.sampledAt;
        if (Double.isNaN(lastSample) || s.sampledAt > lastSample) samples++;
        lastSample = s.sampledAt;
        ready = s.ready && samples >= MIN_SAMPLES && s.sampledAt - inBandSince >= s.settle;
        reason = ready ? "READY" : "Waiting for steady RPM";
    }

    void reset() { ready = false; samples = 0; lastSample = inBandSince = Double.NaN; }
    boolean ready() { return ready; }
    String reason() { return reason; }
}
