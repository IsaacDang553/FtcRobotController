package org.firstinspires.ftc.teamcode.advanced;

/** Experimental stationary lab-only controller. No shared competition gains changed. */
public final class HomeLabVoltageController {
    public static final double TARGET=2250, FF=6.05;
    private double integral, appliedV;
    public static double limit(double battery){return Math.min(6.65,.56*battery);}
    private static double clip(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
    public double update(double raw,double filtered,double battery,double dt){
        if(!Double.isFinite(raw)||raw< -100||raw>=2350||!Double.isFinite(filtered)||!Double.isFinite(battery)||battery<11.5||battery>16||!Double.isFinite(dt)||dt<=0||dt>.25)throw new IllegalArgumentException("Invalid control sample");
        double error=TARGET-filtered;
        // Above target, react to the faster raw measurement as well as the filtered estimate.
        double high=Math.max(raw,filtered);
        double softCap=6.65-.012*Math.max(0,high-2250);
        double upper=Math.max(0,Math.min(Math.min(limit(battery),softCap),appliedV+6*dt));
        double correction=.006*error-.004*Math.max(0,raw-Math.max(TARGET,filtered));
        double candidate=integral;
        if(Math.abs(error)<=100)candidate=clip(integral+.0005*error*dt,-.20,.20);
        else if(integral*error<0)candidate=integral*Math.exp(-dt);
        double wanted=FF+correction+candidate;
        if((wanted>=0&&wanted<=upper)||(wanted>upper&&error<0)||(wanted<0&&error>0))integral=candidate;
        appliedV=clip(FF+correction+integral,0,upper);
        return appliedV/battery;
    }
}
