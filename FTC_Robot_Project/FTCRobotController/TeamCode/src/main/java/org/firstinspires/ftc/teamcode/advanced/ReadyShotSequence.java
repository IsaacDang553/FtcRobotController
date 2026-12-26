package org.firstinspires.ftc.teamcode.advanced;

/** Pure scheduler. A completed transfer command is NOT a confirmed ball or score. */
public final class ReadyShotSequence {
    public enum State { WAIT_READY, FEED, RECOVER, COMPLETE, ABORT }
    public static final double DWELL=.5, MARGIN=.10;
    private final double pulse,deadline,tolerance;
    private final int maxAttempts;
    private double last=Double.NaN,steadySince=Double.NaN,feedStart=Double.NaN;
    private int started,completed;
    private State state=State.WAIT_READY;
    private String reason="Waiting for RPM";
    private boolean band;
    public ReadyShotSequence(double pulseMs,double deadline,int attempts,double tolerance){
        if(!Double.isFinite(pulseMs)||pulseMs<=0||pulseMs>1000||!Double.isFinite(deadline)||deadline<=0||attempts<1||attempts>3||!Double.isFinite(tolerance)||tolerance<30||tolerance>60)throw new IllegalArgumentException("Calibrated pulse 1–1000 ms, 1–3 attempts, tolerance 30–60 RPM required");
        pulse=pulseMs/1000;this.deadline=deadline;maxAttempts=attempts;this.tolerance=tolerance;
    }
    public void abort(String why){if(state!=State.COMPLETE&&state!=State.ABORT){state=State.ABORT;reason=why;}band=false;}
    public double step(double t,double raw,double filtered,boolean safe,boolean staged){
        if(state==State.COMPLETE||state==State.ABORT)return 0;
        if(!safe||!Double.isFinite(t)||t<0||(!Double.isNaN(last)&&(t<=last||t-last>.25))||!Double.isFinite(raw)||!Double.isFinite(filtered)){abort("Invalid/stale sample or stop");return 0;}
        last=t;
        if(t>=deadline){abort("Parking/session deadline");return 0;}
        band=Math.abs(raw-2250)<=100&&Math.abs(filtered-2250)<=tolerance;
        if(state==State.FEED){
            // A committed calibrated one-ball pulse does not chatter with normal speed dip.
            // Significant underspeed is a conservative interruption, not a successful shot.
            if(raw<1500||filtered<1500){abort("Severe RPM loss during pulse; inspect ball path");return 0;}
            if(t-feedStart>=pulse){completed++;steadySince=Double.NaN;state=State.RECOVER;reason="Waiting for fresh recovery";return 0;}
            return 1;
        }
        if(band){if(Double.isNaN(steadySince))steadySince=t;}else steadySince=Double.NaN;
        boolean ready=band&&t-steadySince>=DWELL;
        if(!ready){reason=state==State.RECOVER?"Recovering RPM":"Waiting for RPM";return 0;}
        if(completed==maxAttempts){state=State.COMPLETE;reason="Requested feed pulses and recovery complete";return 0;}
        if(!staged){reason="Waiting for staged ball";return 0;}
        if(t+pulse+MARGIN>deadline){abort("Insufficient time for another feed pulse");return 0;}
        state=State.FEED;feedStart=t;started++;steadySince=Double.NaN;reason="Feeding one calibrated pulse";return 1;
    }
    public State state(){return state;} public int started(){return started;}public int completed(){return completed;}
    public String reason(){return reason;}public boolean inBand(){return band;}
    public boolean terminal(){return state==State.COMPLETE||state==State.ABORT;}
}
