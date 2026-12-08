package org.firstinspires.ftc.teamcode.advanced;

/** Bounded bias correction around the Hub velocity loop, using measured encoder RPM. */
final class FlywheelVelocityTrim {
    private static final double PERIOD = .025;
    private static final double MAX_SAMPLE_GAP = .15;
    private static final double MAX_FRACTION = .12;
    private static final double GAIN_PER_SECOND = 2.0;
    private static final double MAX_RATE = 500;
    private static final double UNWIND_RATE = 750;
    private double target = Double.NaN, offset, started, sampledAt, actualAtSample;
    private double filteredSlope, quietSince = Double.NaN, freezeUntil;
    private double overspeedSince = Double.NaN;
    private int overspeedSamples;
    private boolean limited;
    private boolean spinupAssistEnabled, spinup;

    double update(double now,double requested,double actual,double maxRpm,double tolerance) {
        if(!Double.isFinite(now)||!Double.isFinite(requested)||requested<=0
                ||!Double.isFinite(actual)||!Double.isFinite(maxRpm)||maxRpm<requested
                ||!Double.isFinite(tolerance)||tolerance<=0){reset();return 0;}
        if(target!=requested){
            reset();target=requested;started=sampledAt=now;actualAtSample=actual;
            spinup=spinupAssistEnabled&&actual<.80*target;
            return command(maxRpm);
        }
        double dt=now-sampledAt;
        if(dt<0){reset();return requested;}
        // Fresh encoder feedback can end assist immediately, even between trim-learning ticks.
        if(spinup&&(actual>=.80*target||now-started>=.60)){
            spinup=false;quietSince=Double.NaN;freezeUntil=Math.max(freezeUntil,now+.10);
        }
        if(dt<PERIOD)return command(maxRpm);
        double change=actual-actualAtSample;
        sampledAt=now;actualAtSample=actual;
        if(dt>MAX_SAMPLE_GAP){
            spinup=false;
            filteredSlope=0;quietSince=Double.NaN;freezeUntil=now+.18;
            overspeedSince=Double.NaN;overspeedSamples=0;
            return command(maxRpm);
        }
        // Filter only the learning trend. READY and telemetry still use unfiltered actual RPM.
        filteredSlope+=dt/(.08+dt)*(change/dt-filteredSlope);
        if(spinup){
            double approaching=actual+Math.max(0,filteredSlope)*.08;
            if(actual>=.80*target||approaching>=.90*target||now-started>=.60){
                spinup=false;quietSince=Double.NaN;freezeUntil=now+.10;
            }
        }
        if(spinup)return command(maxRpm);
        boolean transientLoad=Math.abs(change/dt)>Math.max(600,.40*target);
        if(transientLoad){quietSince=Double.NaN;freezeUntil=now+.18;}
        if(actual>target+tolerance){
            if(Double.isNaN(overspeedSince))overspeedSince=now;
            overspeedSamples++;
        }else{overspeedSince=Double.NaN;overspeedSamples=0;}
        if(offset>0&&overspeedSamples>=3&&now-overspeedSince>=.06){
            // Remove learned extra drive sooner after confirmed overspeed. Never turn it into
            // a negative kick or cut the wheel target to zero because of a brief high reading.
            double unwind=Math.min(offset,Math.min(Math.min(UNWIND_RATE,.50*target)*dt,.5*(actual-target)));
            offset-=unwind;
            limited=false;quietSince=Double.NaN;freezeUntil=now+.18;
            return command(maxRpm);
        }
        boolean quiet=Math.abs(filteredSlope)<=Math.max(200,.35*target);
        if(!quiet)quietSince=Double.NaN;
        else if(Double.isNaN(quietSince))quietSince=now;
        if(now-started<.15||now<freezeUntil||Double.isNaN(quietSince)||now-quietSince<.08
                ||actual<.80*target)return command(maxRpm);
        double error=target-actual;
        double deadband=Math.min(5,.15*tolerance);
        if(Math.abs(error)<=deadband){limited=false;return command(maxRpm);}
        // Ease correction when the measured trend predicts reaching target soon. This affects
        // command shaping only; the READY band still uses the current raw encoder reading.
        double predictedError=error-.10*filteredSlope;
        if(error*predictedError<=0)return command(maxRpm);
        double rate=Math.min(MAX_RATE,.25*target);
        double step=Math.max(-rate*dt,Math.min(rate*dt,GAIN_PER_SECOND*predictedError*dt));
        double limit=MAX_FRACTION*target;
        // Explicit anti-windup: the native velocity request stays within the configured maximum.
        double candidate=offset+step;
        offset=Math.max(-limit,Math.min(Math.min(limit,maxRpm-target),candidate));
        limited=Math.abs(candidate-offset)>1e-6;
        return command(maxRpm);
    }
    private double command(double maxRpm){return Math.max(0,Math.min(maxRpm,spinup?1.50*target:target+Math.rint(offset)));}
    // Compatibility with the supply-aware bridge. Relative battery sag alone does not
    // establish excessive current, so it no longer suppresses startup or normal correction.
    // The native controller's protection and configured sustained-current fault remain separate.
    void setSupplyScale(double ignoredScale) { }
    void setSpinupAssist(boolean enabled){if(spinupAssistEnabled!=enabled){spinupAssistEnabled=enabled;reset();}}
    double offsetRpm(){return offset;}
    boolean limited(){return limited;}
    void reset(){target=Double.NaN;offset=0;started=sampledAt=actualAtSample=filteredSlope=freezeUntil=0;quietSince=overspeedSince=Double.NaN;overspeedSamples=0;limited=false;spinup=false;}
}
