package org.firstinspires.ftc.teamcode.advanced;

/** Three observed exits, independent of the number of manually requested pulses. */
public final class HomeShotSequence {
    public enum State { WAIT_READY, FEED, RECOVER, COMPLETE, ABORT }
    private final double pulse, deadline, tolerance;
    private double last=Double.NaN, steady=Double.NaN, appliedAt=Double.NaN;
    private int started, completed, exits, misses;
    private State state=State.WAIT_READY;
    private String reason="Waiting for readiness";
    private boolean qualified,band, ready, releaseRequired, finalRecovery;
    public HomeShotSequence(double ms,double deadline,double tolerance,int count,boolean manual){
        if(!Double.isFinite(ms)||ms<50||ms>3000||!Double.isFinite(deadline)||deadline<=0||deadline>20.5||!Double.isFinite(tolerance)||tolerance<30||tolerance>60||count!=3||!manual)throw new IllegalArgumentException("Invalid calibration parameters");
        pulse=ms/1000;this.deadline=deadline;this.tolerance=tolerance;
    }
    // Only accept a fresh operator observation after an actual acknowledged ON command.
    public boolean observe(boolean exited){
        if(terminal()||started==0||exits>=3||(state==State.FEED&&!Double.isFinite(appliedAt)))return false;
        if(exited){exits++;if(exits==3)finalRecovery=true;}else misses++;
        return true;
    }
    public double step(double t,double raw,double filtered,boolean safe,boolean staged,boolean freshA,boolean aHeld){
        if(terminal())return 0;
        if(!safe||!Double.isFinite(t)||t<0||t>=deadline||(!Double.isNaN(last)&&(t<=last||t-last>.25))||!Double.isFinite(raw)||!Double.isFinite(filtered)){abort("Stop, deadline, or invalid sample");return 0;}
        qualified=false;
        last=t;band=Math.abs(raw-2250)<=100&&Math.abs(filtered-2250)<=tolerance;
        if(!aHeld)releaseRequired=false;
        if(state==State.FEED){
            if(raw<1500||filtered<1500){abort("Severe RPM drop");return 0;}
            if(!Double.isFinite(appliedAt)){abort("Missing feed command acknowledgement");return 0;}
            if(finalRecovery||t-appliedAt>=pulse||!aHeld){finishFeed(aHeld);return 0;}
            return 1;
        }
        if(band){if(Double.isNaN(steady))steady=t;}else steady=Double.NaN;
        ready=band&&t-steady>=.5;
        qualified=ready;
        if(!ready){reason=finalRecovery?"Three exits marked; final recovery":"Waiting for sustained RPM";return 0;}
        if(finalRecovery){state=State.COMPLETE;reason="Three observed exits and final readiness complete";return 0;}
        if(!staged){reason="Waiting for staged ball";return 0;}
        if(releaseRequired){reason="Release A before another feed";return 0;}
        if(!aHeld){reason="READY: hold A";return 0;}
        if(t+.10>=deadline){abort("Insufficient time for another pulse");return 0;}
        started++;state=State.FEED;reason="FEEDING: release A at exit";appliedAt=Double.NaN;steady=Double.NaN;ready=false;return 1;
    }
    void finishFeed(boolean held){
        if(!feeding()||!Double.isFinite(appliedAt))throw new IllegalStateException("Feed was not acknowledged");
        completed++;steady=Double.NaN;ready=false;state=State.RECOVER;releaseRequired=held;
        reason=finalRecovery?"Three exits marked; final recovery":held?"Cap reached; release A":"A released; recovering";
    }
    // Preserve a readiness transition even when held A immediately starts the next feed.
    boolean qualifiedThisSample(){return qualified;}
    public boolean feeding(){return state==State.FEED;}
    public void acknowledgeOn(double t){if(state!=State.FEED||Double.isFinite(appliedAt)||!Double.isFinite(t)||t<last||t>=deadline)throw new IllegalStateException("Invalid command timestamp");appliedAt=t;}
    public double secondsToFeedEnd(double t){return state==State.FEED&&Double.isFinite(appliedAt)?Math.max(0,appliedAt+pulse-t):Double.POSITIVE_INFINITY;}
    public void abort(String why){if(!terminal()){state=State.ABORT;reason=why;}ready=false;}
    public boolean terminal(){return state==State.COMPLETE||state==State.ABORT;}
    public State state(){return state;}public String reason(){return reason;}public int started(){return started;}public int completed(){return completed;}public boolean ready(){return ready;}public boolean inBand(){return band;}public int exits(){return exits;}public int misses(){return misses;}public boolean finishing(){return finalRecovery;}
}
