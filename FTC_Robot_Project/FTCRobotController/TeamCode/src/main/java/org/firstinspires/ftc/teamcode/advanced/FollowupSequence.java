package org.firstinspires.ftc.teamcode.advanced;
/** Shared, pure driver/auto scheduler. Pulse count is not a ball count. */
public final class FollowupSequence {
    public enum State { WAIT_READY, FEED, RECOVER, COMPLETE, ABORT }
    private final double pulse,deadline,tolerance; private final int count,stage;
    private double last=Double.NaN,steady=Double.NaN,on=Double.NaN,releaseSince=Double.NaN;
    private int started,completed; private boolean ready,band,released=true,ackedOff=true;
    private State state=State.WAIT_READY; private String reason="Waiting for readiness";
    public FollowupSequence(int stage,double ms,double deadline,double tolerance){
        if(stage<1||stage>3||!Double.isFinite(ms)||ms<50||ms>1000||!Double.isFinite(deadline)||deadline<=0||deadline>20.5||!Double.isFinite(tolerance)||tolerance<30||tolerance>60)throw new IllegalArgumentException("Invalid follow-up parameters");
        this.stage=stage;count=stage==1?2:stage==2?1:3;pulse=ms/1000;this.deadline=deadline;this.tolerance=tolerance;
    }
    public double step(double t,double raw,double filtered,boolean safe,boolean staged,boolean trigger,boolean feedAllowed){
        if(terminal())return 0;
        if(!safe||!Double.isFinite(t)||t<0||t>=deadline||(!Double.isNaN(last)&&(t<=last||t-last>.25))||!Double.isFinite(raw)||!Double.isFinite(filtered)){abort("Stop, deadline or invalid sample");return 0;}
        last=t;band=Math.abs(raw-2250)<=100&&Math.abs(filtered-2250)<=tolerance;
        if(stage==1&&started>0&&state!=State.FEED&&!released){
            if(!trigger){if(Double.isNaN(releaseSince))releaseSince=t;if(t-releaseSince>=.5)released=true;}else releaseSince=Double.NaN;
        }
        if(state==State.FEED){
            if(!feedAllowed||raw<1500||filtered<1500||!Double.isFinite(on)){abort("Feed interlock, severe RPM loss or missing acknowledgement");return 0;}
            if(t-on>=pulse){completed++;state=State.RECOVER;steady=Double.NaN;ready=false;ackedOff=false;reason="Waiting for OFF acknowledgement and recovery";return 0;}
            return 1; // driver release permits the current pulse to finish; never starts another until request
        }
        if(!ackedOff){abort("Missing OFF acknowledgement");return 0;}
        if(band&&feedAllowed){if(Double.isNaN(steady))steady=t;}else steady=Double.NaN;
        ready=band&&feedAllowed&&t-steady>=.5;
        if(!ready){reason="Waiting for stationary sustained RPM";return 0;}
        if(completed==count){state=State.COMPLETE;reason="Pulses and final recovery complete";return 0;}
        if(!staged){reason="Waiting for staged ball";return 0;}
        if(stage!=3&&!trigger){reason="READY: hold right trigger";return 0;}
        if(stage==1&&!released){reason="Release trigger for 0.5 s then press for second pulse";return 0;}
        if(t+pulse+.10>=deadline){abort("Insufficient time for another pulse");return 0;}
        started++;released=false;releaseSince=Double.NaN;state=State.FEED;on=Double.NaN;steady=Double.NaN;ready=false;reason="Fixed feed";return 1;
    }
    public void acknowledgeOn(double t){if(state!=State.FEED||Double.isFinite(on)||!Double.isFinite(t)||t<last||t>=deadline)throw new IllegalStateException("Invalid ON acknowledgement");on=t;}
    public void acknowledgeOff(double t){if(state!=State.RECOVER||ackedOff||!Double.isFinite(t)||t<last||t>=deadline)throw new IllegalStateException("Invalid OFF acknowledgement");ackedOff=true;steady=Double.NaN;}
    public double secondsToFeedEnd(double t){return state==State.FEED&&Double.isFinite(on)?Math.max(0,on+pulse-t):Double.POSITIVE_INFINITY;}
    public void abort(String why){if(!terminal()){state=State.ABORT;reason=why;}ready=false;}
    public boolean terminal(){return state==State.COMPLETE||state==State.ABORT;}
    public State state(){return state;}public String reason(){return reason;}public int started(){return started;}public int completed(){return completed;}public boolean ready(){return ready;}public boolean inBand(){return band;}
    public static double driveCommand(int stage,double t,double stick,boolean held){return stage==2&&held&&Double.isFinite(t)&&t>=2&&t<4&&Double.isFinite(stick)&&stick<=-.5?.20:0;}
}
