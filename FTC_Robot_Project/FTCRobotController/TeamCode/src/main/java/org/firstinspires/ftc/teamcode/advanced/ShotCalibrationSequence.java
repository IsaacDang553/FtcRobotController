package org.firstinspires.ftc.teamcode.advanced;

/** Pure calibration scheduler. A feed pulse is a command, never evidence of a ball exit. */
public final class ShotCalibrationSequence {
    public enum State { WAIT_READY, FEED, RECOVER, COMPLETE, ABORT }
    private final double pulse, deadline, tolerance;
    private final int count;
    private final boolean manual;
    private double last=Double.NaN, steady=Double.NaN, appliedAt=Double.NaN;
    private int started, completed;
    private State state=State.WAIT_READY;
    private String reason="Waiting for readiness";
    private boolean band, ready;
    public ShotCalibrationSequence(double ms,double deadline,double tolerance,int count,boolean manual){
        if(!Double.isFinite(ms)||ms<50||ms>1000||!Double.isFinite(deadline)||deadline<=0||deadline>20.5||!Double.isFinite(tolerance)||tolerance<30||tolerance>60||count<1||count>3||manual&&count!=1)throw new IllegalArgumentException("Invalid calibration parameters");
        pulse=ms/1000;this.deadline=deadline;this.tolerance=tolerance;this.count=count;this.manual=manual;
    }
    public double step(double t,double raw,double filtered,boolean safe,boolean staged,boolean freshA,boolean aHeld){
        if(terminal())return 0;
        if(!safe||!Double.isFinite(t)||t<0||t>=deadline||(!Double.isNaN(last)&&(t<=last||t-last>.25))||!Double.isFinite(raw)||!Double.isFinite(filtered)){abort("Stop, deadline, or invalid sample");return 0;}
        last=t;band=Math.abs(raw-2250)<=100&&Math.abs(filtered-2250)<=tolerance;
        if(state==State.FEED){
            if(raw<1500||filtered<1500){abort("Severe RPM drop");return 0;}
            if(!Double.isFinite(appliedAt)){abort("Missing feed command acknowledgement");return 0;}
            if(t-appliedAt>=pulse||manual&&!aHeld){completed++;steady=Double.NaN;ready=false;state=State.RECOVER;reason="Pulse ended; waiting for fresh readiness";return 0;}
            return 1;
        }
        if(band){if(Double.isNaN(steady))steady=t;}else steady=Double.NaN;
        ready=band&&t-steady>=.5;
        if(!ready){reason="Waiting for sustained RPM";return 0;}
        if(completed==count){state=State.COMPLETE;reason="Pulses and final recovery complete";return 0;}
        if(!staged){reason="Waiting for staged ball";return 0;}
        if(started==0&&(!freshA||!aHeld)){reason="READY: press A";return 0;}
        if(t+pulse+.10>=deadline){abort("Insufficient time for another pulse");return 0;}
        started++;state=State.FEED;reason=manual?"Metered feed: release A to end":"Fixed feed";appliedAt=Double.NaN;steady=Double.NaN;ready=false;return 1;
    }
    public void acknowledgeOn(double t){if(state!=State.FEED||Double.isFinite(appliedAt)||!Double.isFinite(t)||t<last||t>=deadline)throw new IllegalStateException("Invalid command timestamp");appliedAt=t;}
    public double secondsToFeedEnd(double t){return state==State.FEED&&Double.isFinite(appliedAt)?Math.max(0,appliedAt+pulse-t):Double.POSITIVE_INFINITY;}
    public void abort(String why){if(!terminal()){state=State.ABORT;reason=why;}ready=false;}
    public boolean terminal(){return state==State.COMPLETE||state==State.ABORT;}
    public State state(){return state;}public String reason(){return reason;}public int started(){return started;}public int completed(){return completed;}public boolean ready(){return ready;}public boolean inBand(){return band;}
}
