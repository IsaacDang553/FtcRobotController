package org.firstinspires.ftc.teamcode.advanced;
/** Pure virtual-shot scheduler. No hardware, no feeding, no claim of calibrated shot timing. */
public final class ShotDryRunPlanner {
    public enum State { WAIT_READY, VIRTUAL_FEED, WAIT_RECOVERY, COMPLETE, ABORT }
    private final int count;private final double feed, deadline;private int completed;private double end=Double.NaN,last=Double.NaN;private State state=State.WAIT_READY;private boolean sawNotReady;
    public ShotDryRunPlanner(int count,double virtualFeedSeconds,double deadlineSeconds){
        if(count<1||count>3||!Double.isFinite(virtualFeedSeconds)||virtualFeedSeconds<=0||virtualFeedSeconds>1||!Double.isFinite(deadlineSeconds)||deadlineSeconds<=0||deadlineSeconds>30)throw new IllegalArgumentException("Invalid virtual schedule");
        this.count=count;feed=virtualFeedSeconds;deadline=deadlineSeconds;
    }
    public State step(double elapsed,boolean freshReady,boolean safe){
        if(state==State.COMPLETE||state==State.ABORT)return state;
        if(!safe||!Double.isFinite(elapsed)||elapsed<0||(!Double.isNaN(last)&&elapsed<last)||elapsed>=deadline)return state=State.ABORT;
        last=elapsed;
        if(state==State.VIRTUAL_FEED||state==State.WAIT_RECOVERY){if(!freshReady)sawNotReady=true;}
        if(state==State.VIRTUAL_FEED&&elapsed>=end){completed++;state=completed==count?State.COMPLETE:State.WAIT_RECOVERY;return state;}
        if((state==State.WAIT_READY||state==State.WAIT_RECOVERY&&sawNotReady)&&freshReady){if(elapsed+feed>deadline)return state=State.ABORT;end=elapsed+feed;sawNotReady=false;state=State.VIRTUAL_FEED;}
        return state;
    }
    public int virtualCompleted(){return completed;}
}
