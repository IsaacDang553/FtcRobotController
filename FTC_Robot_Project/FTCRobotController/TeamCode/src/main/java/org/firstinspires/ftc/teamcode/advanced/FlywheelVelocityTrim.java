package org.firstinspires.ftc.teamcode.advanced;

/** Slow bounded bias correction around the Hub velocity loop, using measured encoder RPM. */
final class FlywheelVelocityTrim {
    private static final double PERIOD = .05;
    private static final double MAX_SAMPLE_GAP = .15;
    private static final double MAX_FRACTION = .12;
    private static final double GAIN_PER_SECOND = 1.0;
    private static final double MAX_RATE = 125;
    private double target = Double.NaN, offset, started, sampledAt, actualAtSample;
    private double filteredSlope, quietSince = Double.NaN, freezeUntil;

    double update(double now,double requested,double actual,double maxRpm,double tolerance) {
        if(!Double.isFinite(now)||!Double.isFinite(requested)||requested<=0
                ||!Double.isFinite(actual)||!Double.isFinite(maxRpm)||maxRpm<requested
                ||!Double.isFinite(tolerance)||tolerance<=0){reset();return 0;}
        if(target!=requested){
            reset();target=requested;started=sampledAt=now;actualAtSample=actual;
            return requested;
        }
        double dt=now-sampledAt;
        if(dt<0){reset();return requested;}
        if(dt<PERIOD)return command(maxRpm);
        double change=actual-actualAtSample;
        sampledAt=now;actualAtSample=actual;
        if(dt>MAX_SAMPLE_GAP){
            filteredSlope=0;quietSince=Double.NaN;freezeUntil=now+.25;
            return command(maxRpm);
        }
        // Filter only the learning trend. READY and telemetry still use unfiltered actual RPM.
        filteredSlope+=dt/(.20+dt)*(change/dt-filteredSlope);
        boolean transientLoad=Math.abs(change)>Math.max(50,.025*target);
        if(transientLoad){quietSince=Double.NaN;freezeUntil=now+.25;}
        boolean quiet=Math.abs(filteredSlope)<=Math.max(150,.15*target);
        if(!quiet)quietSince=Double.NaN;
        else if(Double.isNaN(quietSince))quietSince=now;
        if(now-started<.35||now<freezeUntil||Double.isNaN(quietSince)||now-quietSince<.15
                ||actual<.80*target)return command(maxRpm);
        double error=target-actual;
        double deadband=Math.min(5,.15*tolerance);
        if(Math.abs(error)<=deadband)return command(maxRpm);
        double rate=Math.min(MAX_RATE,.10*target);
        double step=Math.max(-rate*dt,Math.min(rate*dt,GAIN_PER_SECOND*error*dt));
        double limit=MAX_FRACTION*target;
        // Explicit anti-windup: the native velocity request stays within the configured maximum.
        offset=Math.max(-limit,Math.min(Math.min(limit,maxRpm-target),offset+step));
        return command(maxRpm);
    }
    private double command(double maxRpm){return Math.max(0,Math.min(maxRpm,target+Math.rint(offset)));}
    double offsetRpm(){return offset;}
    void reset(){target=Double.NaN;offset=0;started=sampledAt=actualAtSample=filteredSlope=freezeUntil=0;quietSince=Double.NaN;}
}
