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
    private boolean fastResponse, recovery, recoveryArmed;
    private static final double START_EXTRA_FRACTION = .45;
    private double startupExtra;
    private double approachReduction;
    private double overspeedReduction;
    private boolean learningStartup;
    private double recoveryUntil, recoveryExtra, settledSince = Double.NaN;
    private int dipSamples;

    double update(double now,double requested,double actual,double maxRpm,double tolerance) {
        if(!Double.isFinite(now)||!Double.isFinite(requested)||requested<=0
                ||!Double.isFinite(actual)||!Double.isFinite(maxRpm)||maxRpm<requested
                ||!Double.isFinite(tolerance)||tolerance<=0){reset();return 0;}
        if(target!=requested){
            reset();target=requested;started=sampledAt=now;actualAtSample=actual;
            spinup=spinupAssistEnabled&&actual<.80*target;
            learningStartup = spinup && fastResponse;
            startupExtra = Math.min(START_EXTRA_FRACTION * target, Math.max(0, .85 * target - actual));
            return command(maxRpm);
        }
        double dt=now-sampledAt;
        if(dt<0){reset();return requested;}
        // Fresh encoder feedback can end assist immediately, even between trim-learning ticks.
        if(spinup&&(actual >= (fastResponse ? .85 * target : .80 * target) || now-started>=.60)){
            spinup=false;quietSince=Double.NaN;freezeUntil=Math.max(freezeUntil,now+.10);
        }
        // End the temporary shot boost on every fresh reading, including between learning ticks.
        if(recovery&&(actual>=target-.5*tolerance||now>=recoveryUntil))endRecovery(now);
        if (actual <= target + tolerance) overspeedReduction = 0;
        if (actual < .75 * target || actual < actualAtSample) approachReduction = 0;
        if(dt<(fastResponse?.020:PERIOD))return command(maxRpm);
        double change=actual-actualAtSample;
        sampledAt=now;actualAtSample=actual;
        if(dt>MAX_SAMPLE_GAP){
            spinup=false;
            overspeedReduction=approachReduction=0;
            learningStartup=false;
            recovery=recoveryArmed=false;recoveryExtra=0;settledSince=Double.NaN;dipSamples=0;
            filteredSlope=0;quietSince=Double.NaN;freezeUntil=now+.18;
            overspeedSince=Double.NaN;overspeedSamples=0;
            return command(maxRpm);
        }
        // Filter only the learning trend. READY and telemetry still use unfiltered actual RPM.
        filteredSlope+=dt/(.08+dt)*(change/dt-filteredSlope);
        // Ease drive before crossing the band only while fresh samples confirm a fast rise.
        approachReduction = 0;
        if (learningStartup && now - started < 2 && actual >= .75 * target && change > 0) {
            double rise = Math.max(0, Math.min(filteredSlope, change / dt));
            double projectedExcess = actual + .10 * rise - target - tolerance;
            approachReduction = Math.min(.20 * target, Math.max(0, projectedExcess));
        }
        if (spinup && fastResponse) {
            // Allow for encoder and command latency as the wheel approaches the ready band.
            double risingRate = Math.max(0, Math.max(filteredSlope, .65 * change / dt));
            double remaining = .85 * target - actual - .12 * risingRate;
            startupExtra = Math.max(0, Math.min(START_EXTRA_FRACTION * target, Math.rint(remaining)));
        } else if(spinup){
            double approaching=actual+Math.max(0,filteredSlope)*.08;
            if(actual>=.80*target||approaching>=.90*target||now-started>=.60){
                spinup=false;quietSince=Double.NaN;freezeUntil=now+.10;
            }
        }
        if(spinup)return command(maxRpm);
        if(fastResponse&&updateRecovery(now,actual,tolerance,change,dt))return command(maxRpm);
        if (recoveryArmed || now - started >= 2.0) learningStartup = false;
        boolean transientLoad=Math.abs(change/dt)>Math.max(600,.40*target);
        if(transientLoad){quietSince=Double.NaN;freezeUntil=now+(learningStartup ? .04 : .18); }
        if(actual>target+tolerance){
            if(Double.isNaN(overspeedSince))overspeedSince=now;
            overspeedSamples++;
        }else{overspeedSince=Double.NaN;overspeedSamples=0;}
        // After confirmed overspeed, unload the wheel. Release early when it is already slowing.
        if (fastResponse && overspeedSamples >= 2 && now - overspeedSince >= .020) {
            double fallingRate = Math.min(0, Math.min(filteredSlope, .65 * change / dt));
            double projectedExcess = actual + .12 * fallingRate - target - tolerance;
            overspeedReduction = Math.min(.30 * target, 1.25 * Math.max(0, projectedExcess));
            if (overspeedReduction > 0) {
                offset = Math.min(0, offset);
                learningStartup = false;
                quietSince = Double.NaN;
                freezeUntil = now + .10;
                return command(maxRpm);
            }
        }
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
        if(now-started<.15||now<freezeUntil||Double.isNaN(quietSince)||now-quietSince<(fastResponse?.05:.08)
                ||actual<.80*target)return command(maxRpm);
        double error=target-actual;
        double deadband=Math.min(5,.15*tolerance);
        if(Math.abs(error)<=deadband){limited=false;return command(maxRpm);}
        // Ease correction when the measured trend predicts reaching target soon. This affects
        // command shaping only; the READY band still uses the current raw encoder reading.
        double predictedError=error-.10*filteredSlope;
        if(error*predictedError<=0)return command(maxRpm);
        double rate = learningStartup ? Math.min(2200, .95 * target)
                : Math.min(fastResponse ? 800 : MAX_RATE, (fastResponse ? .35 : .25) * target);
        double gain = learningStartup ? 12.0 : (fastResponse ? 3.0 : GAIN_PER_SECOND);
        double step=Math.max(-rate*dt,Math.min(rate*dt,gain*predictedError*dt));
        double limit=MAX_FRACTION*target;
        // Explicit anti-windup: the native velocity request stays within the configured maximum.
        double candidate=offset+step;
        offset=Math.max(-limit,Math.min(Math.min(limit,maxRpm-target),candidate));
        limited=Math.abs(candidate-offset)>1e-6;
        return command(maxRpm);
    }
    /** One bounded pulse per confirmed drop; the steady correction never learns the pulse. */
    private boolean updateRecovery(double now,double actual,double tolerance,double change,double dt){
        // The impact can keep the slower filtered slope negative during a real rebound.
        // Use part of a clearly measured rise to taper the kick before velocity overshoots.
        double reboundRate = Math.max(0, filteredSlope);
        if (change >= Math.max(5, .1 * tolerance)) {
            reboundRate = Math.max(reboundRate, .65 * change / dt);
        }
        double approaching = actual + .04 * reboundRate;
        if(recovery){
            if(now>=recoveryUntil||approaching>=target-.5*tolerance){
                endRecovery(now);
            }else{
                double predictedError=target-approaching;
                recoveryExtra=Math.min(.30*target,Math.max(0,1.4*predictedError));
                return true;
            }
        }
        if(Math.abs(actual-target)<=tolerance){
            dipSamples=0;
            if(Double.isNaN(settledSince))settledSince=now;
            if(now-settledSince>=.08)recoveryArmed=true;
        }else{
            settledSince=Double.NaN;
            // Two separated low readings reject an isolated encoder spike. A stopped or
            // nearly stopped rotor stays with the normal fault/timeout path instead.
            boolean dip=target-actual>Math.max(1.25*tolerance,.025*target)&&actual>=.30*target;
            dipSamples=recoveryArmed&&dip?dipSamples+1:0;
            if(dipSamples>=2){
                if (approaching >= target - .5 * tolerance) return false;
                recovery=true;recoveryArmed=false;dipSamples=0;
                recoveryUntil=now+.22;
                recoveryExtra=Math.min(.30*target,Math.max(0,1.4*(target-approaching)));
                quietSince=Double.NaN;
                return true;
            }
        }
        return false;
    }
    private void endRecovery(double now){
        recovery=false;recoveryExtra=0;settledSince=Double.NaN;dipSamples=0;
        quietSince=Double.NaN;freezeUntil=Math.max(freezeUntil,now+.12);
    }
    private double command(double maxRpm){
        double request=spinup?(fastResponse ? target + startupExtra : 1.50 * target):target+Math.rint(offset)+recoveryExtra-overspeedReduction;
        return Math.max(0,Math.min(maxRpm,request - approachReduction));
    }
    // Compatibility with the supply-aware bridge. Relative battery sag alone does not
    // establish excessive current, so it no longer suppresses startup or normal correction.
    // The native controller's protection and configured sustained-current fault remain separate.
    void setSupplyScale(double ignoredScale) { }
    void setSpinupAssist(boolean enabled){if(spinupAssistEnabled!=enabled){spinupAssistEnabled=enabled;reset();}}
    void setFastResponse(boolean enabled){if(fastResponse!=enabled){fastResponse=enabled;reset();}}
    boolean assisting(){return spinup||recovery;}
    double offsetRpm(){return offset;}
    boolean limited(){return limited;}
    void reset(){overspeedReduction=approachReduction=0;learningStartup=false;target=Double.NaN;offset=0;started=sampledAt=actualAtSample=filteredSlope=freezeUntil=0;quietSince=overspeedSince=Double.NaN;overspeedSamples=0;limited=false;spinup=false;recovery=recoveryArmed=false;recoveryExtra=recoveryUntil=0;settledSince=Double.NaN;dipSamples=0;}
}
