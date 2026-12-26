package org.firstinspires.ftc.teamcode.advanced;

/** Learns a bounded session-only trim between completed trials, never during a run. */
public final class FeedforwardTrialLearner {
    private double sum=0,first=Double.NaN,last=Double.NaN; private int count=0;
    public void observe(double t,double rpm,double raw,double duty,double battery,boolean ready){
        if(!ready||!Double.isFinite(t)||t<11||t>=12||!Double.isFinite(rpm)||!Double.isFinite(raw)||
            Math.abs(rpm-2250)>30||Math.abs(raw-2250)>100||!Double.isFinite(duty)||duty<=0||duty>.56||
            !Double.isFinite(battery)||battery<10.8||battery>16||(!Double.isNaN(last)&&t<=last))return;
        double volts=duty*battery;
        if(volts>=AdaptiveFeedforwardPI.limit(2250,battery)-.04)return; // no learning from saturated samples
        double estimate=volts+AdaptiveFeedforwardPI.SLOPE*(2250-rpm);
        if(Math.abs(estimate-AdaptiveFeedforwardPI.feedforward(2250))>.25)return;
        if(count==0)first=t;
        last=t;sum+=estimate;count++;
    }
    public int count(){return count;}
    public boolean eligible(){return count>=10&&last-first>=.5;}
    public double estimate(){return count==0?Double.NaN:sum/count;}
    public double nextTrim(double prior,boolean committed){
        if(!Double.isFinite(prior)||Math.abs(prior)>AdaptiveFeedforwardPI.MAX_TRIM)throw new IllegalArgumentException("Invalid prior");
        if(!committed||!eligible())return prior;
        double residual=estimate()-AdaptiveFeedforwardPI.feedforward(2250);
        return Math.max(-AdaptiveFeedforwardPI.MAX_TRIM,Math.min(AdaptiveFeedforwardPI.MAX_TRIM,.5*prior+.5*residual));
    }
}
