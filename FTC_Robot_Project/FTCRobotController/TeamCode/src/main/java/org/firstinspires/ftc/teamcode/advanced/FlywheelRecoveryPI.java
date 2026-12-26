package org.firstinspires.ftc.teamcode.advanced;

/** V8.7: unchanged V8.6 PI plus tracking of an intentional reduced-output pulse. */
public final class FlywheelRecoveryPI {
    public static final double K=420.71446446, V0=1.06319777, TAU=2.67401069;
    public static final double KP=0.0035, KI=0.0010, INTEGRAL_ZONE_RPM=150.0;
    public static double maxDuty(double target){return target<=2200?.54:.56;}
    public static double maxVoltage(double target){return target<=2200?6.45:6.65;}
    public static double limit(double target,double battery){return Math.min(maxVoltage(target),maxDuty(target)*battery);}
    private double integral=0, appliedV=0;
    public void reset(){integral=0;appliedV=0;}
    /** Freeze integral during a planned external power reduction; track actual command for slew-limited return. */
    public void trackReducedOutput(double duty,double battery){
        if(!Double.isFinite(duty)||duty<0||!Double.isFinite(battery)||battery<10.8||battery>16||duty>maxDuty(2250)||duty*battery>limit(2250,battery)+1e-9)
            throw new IllegalArgumentException("Invalid pulse output");
        appliedV=duty*battery;
    }
    private static double clip(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
    public double update(double target,double rpm,double battery,double dt){
        if(!Double.isFinite(target)||target<0||target>2250||!Double.isFinite(rpm)||rpm<0||
           !Double.isFinite(battery)||battery<10.8||battery>16||!Double.isFinite(dt)||dt<=0||dt>.25)
            throw new IllegalArgumentException("Invalid PI input");
        if(target==0){reset();return 0;}
        double limit=limit(target,battery);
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
