package org.firstinspires.ftc.teamcode;

/** Experimental per-move friction/voltage compensation for individual translation Blocks.
 * Units: inches, seconds, volts and normalized motor power. No hardware dependencies.
 * V7 directional floors are informed by measured breakaway commands; recovery and voltage bounds remain provisional.
 */
final class AdaptiveTranslation {
    static final double REFERENCE_VOLTAGE = 12.5;
    
    static final double MAX_BOOST = 0.06;
    static final double WINDOW_SECONDS = 0.30;
    static final double RECOVERY_DISTANCE = 6.0;
    static final double BRAKE_DECEL = 60.0; // assumed in/s^2; verify experimentally
    private double windowTime, windowProgress;
    private double boost, velocity;
    private double voltage = Double.NaN;

    static double voltageScale(double volts) {
        if (!Double.isFinite(volts) || volts < 9.0 || volts > 16.0) return 1.0;
        return clamp(REFERENCE_VOLTAGE / volts, 0.90, 1.15);
    }

    static double directionFloor(double forward, double left) {
        return CalibratedDynamics.directionFloor(forward, left);
    }

    void setVoltage(double volts) { voltage = volts; }
    double voltage() { return voltage; }
    double velocity() { return velocity; }
    double boost() { return boost; }

    /** Check measured along-track speed before the independent watchdog expires.
     * Never extend watchdog timing; only boost a slow, near-target approach.
     * Prior command is actual normalized translation magnitude after wheel limiting.
     */
    boolean observe(double elapsed, double progress, double remaining,
                    double previousPower, double powerLimit) {
        double dt = elapsed - windowTime;
        if (dt < WINDOW_SECONDS) return false;
        velocity = (progress - windowProgress) / dt;
        windowTime = elapsed;
        windowProgress = progress;
        if (remaining > 0.75 && remaining <= RECOVERY_DISTANCE && previousPower >= 0.10
                && previousPower < powerLimit - 0.005 && velocity >= -0.10 && velocity < 0.60) {
            boost = Math.min(MAX_BOOST, boost + 0.02);
        } else if (velocity >= 1.0 || remaining > RECOVERY_DISTANCE || remaining <= 0.75) {
            boost = Math.max(0.0, boost - 0.02);
        }
        return true;
    }

    /** Voltage compensation is applied before ramp/cruise/wheel caps. */
    double requested(double remaining, double forward, double left, boolean forwardDrive) {
        double floor = directionFloor(forward, left);
        double proportional = (forwardDrive ? 0.035 : 0.045) * Math.max(0.0, remaining);
        return (Math.max(floor, proportional) + boost) * voltageScale(voltage);
    }

    /** Bounded speed-based early braking, never outside the existing 0.75 in along tolerance.
     * Only a small extra margin is allowed until braking dynamics are measured.
     */
    double brakeMargin(double base) {
        double v = Math.max(0.0, velocity);
        return base + Math.min(0.25, Math.min(0.70 - base, v * v / (2 * BRAKE_DECEL)));
    }

    private static double clamp(double x, double min, double max) {
        return Math.max(min, Math.min(max, x));
    }
}
