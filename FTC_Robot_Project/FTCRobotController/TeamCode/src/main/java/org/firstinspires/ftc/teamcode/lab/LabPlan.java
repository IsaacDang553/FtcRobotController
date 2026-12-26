package org.firstinspires.ftc.teamcode.lab;

/** Closed catalog. No network, preferences or user-entered powers. */
public final class LabPlan {
    public static final String[] SUITES={"A","B","C","D","E"};
    private static final double[][] DESIGN={
        {.08,.14,0},{.08,-.05,90},{.08,-.14,90},{.08,-.05,0},
        {.15,-.14,0},{.08,.14,90},{.08,.05,0},{.08,-.14,0}};
    private static final String[] PROFILE={"baseline pulse","trapezoid","S curve","quintic","constrained"};
    public final int suite,index;
    public final double seconds,angle,magnitude,turn;
    public final String name;
    public static int count(int s){return new int[]{1,16,8,10,1}[s];}
    public LabPlan(int s,int i){
        if(s<0||s>=SUITES.length||i<0||i>=count(s))throw new IllegalArgumentException("Unknown preset");
        suite=s;index=i;
        angle=s==1?(i%8)*45:s==2?DESIGN[i][2]:0;
        magnitude=s==1?.14:s==2?DESIGN[i][0]:0;
        turn=s==2?DESIGN[i][1]:0;
        seconds=s==0?12:s==1?(i<8?.75:1.2):s==2?.75:s==3?2.5:0;
        name=s==0?"Unloaded PI + shadows":s==1?((i<8?"Pulse ":"Ramp ")+(int)angle+" deg"):
            s==2?("Coupled "+(int)angle+" deg "+magnitude+" / "+turn):
            s==3?(PROFILE[i%5]+(i<5?" straight":" arc")):"Integrated / transfer deferred";
    }
    public boolean spin(){return suite==0;}
    public boolean ramp(){return suite==1&&index>=8;}
    // D trajectories require separate tracking review. E has no powered implementation.
    public boolean available(){return suite<=2;}
    public String setup(){
        return spin()?"Secured + empty, backstop, cool, Core Hex":
            !available()?"PREVIEW ONLY / review required":"Empty, cool, Pinpoint, floor, clear >=36 in all sides";
    }
    public String bounds(){
        return spin()?"12 s | 2250 RPM | no feed":suite==4?"No powered plan":
            seconds+" s | cutoff 8 in / "+(suite==1?8:25)+" deg | review coast clearance";
    }
    public static final class Gate {
        public enum State { REVIEW, ARMED, RUNNING, LOCKED }
        public State state=State.REVIEW;
        private boolean y=true,rb=true;
        private double until;
        public boolean input(double now,boolean confirm,boolean hold,boolean cancel,boolean valid){
            boolean newY=confirm&&!y,newRB=hold&&!rb;
            y=confirm;rb=hold;
            if(state==State.LOCKED||state==State.RUNNING)return false;
            if(!valid||cancel||!Double.isFinite(now)){state=State.REVIEW;return false;}
            if(state==State.ARMED&&now>=until)state=State.REVIEW;
            if(newY&&!hold){state=State.ARMED;until=now+5;}
            if(state==State.ARMED&&newRB&&!confirm){state=State.RUNNING;return true;}
            if(hold)state=State.REVIEW;
            return false;
        }
        public void finish(boolean fault){
            if(fault||state==State.LOCKED)state=State.LOCKED;
            else state=State.REVIEW;
            y=rb=true;
        }
    }
}
