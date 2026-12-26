package org.firstinspires.ftc.teamcode.advanced;

/** V8.5: V8.3 gains, limited additional voltage headroom for unloaded diagnostics only. */
public final class CompetitionHeadroomPI {
    public static final double K=420.71446446, V0=1.06319777, TAU=2.67401069;
    public static final double KP=0.0035, KI=0.0010, INTEGRAL_ZONE_RPM=150.0;
    public static final double MAX_DUTY=.52, MAX_V=6.25;
    private double integral=0, appliedV=0;
    public void reset(){integral=0;appliedV=0;}
    private static double clip(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
    public double update(double target,double rpm,double battery,double dt){
        if(!Double.isFinite(target)||target<0||target>2100||!Double.isFinite(rpm)||rpm<0||
           !Double.isFinite(battery)||battery<10.8||battery>16||!Double.isFinite(dt)||dt<=0||dt>.25)
            throw new IllegalArgumentException("Invalid PI input");
        if(target==0){reset();return 0;}
        double limit=Math.min(MAX_V,MAX_DUTY*battery);
        double e=target-rpm, ff=V0+target/K;
        // A bounded voltage slew avoids abrupt current transients. Include it in anti-windup.
        double upper=Math.min(limit,appliedV+6.0*dt);
        double lower=0;
        // Avoid building up integral while accelerating far from target.
        // Permit unwinding outside the zone, but never increase integral magnitude there.
        double candidate=integral;
        if(Math.abs(e)<=INTEGRAL_ZONE_RPM) candidate=clip(integral+KI*e*dt,-limit,limit);
        else if(integral*e<0) {
            double next=integral+KI*e*dt;
            candidate=integral*next<=0?0:next;
        }
        double raw=ff+KP*e+candidate;
        if((raw>=lower&&raw<=upper)||(raw>upper&&e<0)||(raw<lower&&e>0))integral=candidate;
        appliedV=clip(ff+KP*e+integral,lower,upper);
        return appliedV/battery;
    }
}
