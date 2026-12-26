package org.firstinspires.ftc.teamcode;

/** V7 preliminary empirical model, identified from LabExport-76372028.zip.
 * Units: inches, seconds, degrees, volts, normalized peak wheel command.
 * Pulse speeds are not steady-state or maximum speeds. Do not extrapolate.
 */
public final class CalibratedDynamics {
    private CalibratedDynamics() {}
    private static final double[] FLOOR = {.19,.24,.21,.24,.17,.23,.21,.24};
    private static final double[] POWERS = {.14,.20,.26,.32};
    private static final double[] FORWARD_SPEED = {4.963,8.795,12.665,17.856};
    private static final double[] LEFT_SPEED = {2.097,6.009,9.438,14.015};
    public static double directionFloor(double forward, double left) {
        if (!Double.isFinite(forward) || !Double.isFinite(left) || Math.hypot(forward,left)<1e-9) return FLOOR[0];
        double oct = (Math.toDegrees(Math.atan2(left,forward))+360)%360/45;
        int i=(int)Math.floor(oct); double frac=oct-i;
        return FLOOR[i]*(1-frac)+FLOOR[(i+1)%8]*frac;
    }
    /** Only measured forward/left direction; high-voltage dataset. NaN outside evidence. */
    public static double pulseSpeed(double power, boolean leftStrafe) {
        if (!Double.isFinite(power)||power<POWERS[0]||power>POWERS[3]) return Double.NaN;
        double[] speeds=leftStrafe?LEFT_SPEED:FORWARD_SPEED;
        for(int i=1;i<POWERS.length;i++)if(power<=POWERS[i]){
            double f=(power-POWERS[i-1])/(POWERS[i]-POWERS[i-1]);
            return speeds[i-1]+f*(speeds[i]-speeds[i-1]);
        }
        return speeds[3];
    }
    /** Fits cut-to-settled displacement against the last recorded pre-cut velocity.
     * For directions without pulse measurements, use the larger of the two fitted distances.
     * Clamp speed to observed range; do not extrapolate quadratic beyond samples.
     */
    public static double translationCoast(double speed, double forward, double left) {
        double vf=clamp(speed,0,18.112346), vs=clamp(speed,0,14.068937);
        double f=.05512468*vf+.00072064*vf*vf;
        double s=.02588516*vs+.00202924*vs*vs;
        if (forward>0 && Math.abs(left)<.10*Math.abs(forward)) return f;
        if (left>0 && Math.abs(forward)<.10*Math.abs(left)) return s;
        return Math.max(f,s); // conservative proxy for unmeasured directions
    }
    public static double turnCoast(double speed, double direction) {
        double v=clamp(speed,0,direction<0?68.888204:69.060443);
        return direction<0?.00851509*v+.00025552*v*v:.01242382*v+.00020185*v*v;
    }
    // Small allowance for controller polling and bias towards stopping just before target.
    // These allowances are engineering choices, NOT fitted physical constants.
    static double translationCutoff(double speed,double forward,double left) {
        return clamp(.12+translationCoast(speed,forward,left)+.03*clamp(speed,0,18.12),.12,2.0);
    }
    static double turnCutoff(double speed,double direction) {
        return clamp(.20+turnCoast(speed,direction)+.02*clamp(speed,0,69.1),.20,3.0);
    }
    static double clamp(double x,double lo,double hi) {
        if(!Double.isFinite(x))return lo;
        return Math.max(lo,Math.min(hi,x));
    }
    /** Short, independent speed window; never changes the 1.5s safety watchdog. */
    static final class SpeedWindow {
        private double time, progress, speed;
        private boolean valid;
        void update(double now,double pos) {
            double dt=now-time;
            if(dt<.06)return;
            double v=(pos-progress)/dt;
            valid=dt<=.30&&Double.isFinite(v);
            speed=valid?Math.max(0,v):0;
            time=now;progress=pos;
        }
        boolean valid(){return valid;}
        double speed(){return speed;}
    }
}
