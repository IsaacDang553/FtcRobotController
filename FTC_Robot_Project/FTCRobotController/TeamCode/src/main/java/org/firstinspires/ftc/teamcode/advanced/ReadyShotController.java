package org.firstinspires.ftc.teamcode.advanced;

/** V9.1 voltage controller reconstructed from recorded coefficients and replayed logs. */
public final class ReadyShotController {
    public static final double TARGET=2250, FF=1.08536695+.00240212*TARGET+.03231;
    private double integral, appliedV;
    public static double limit(double battery){return Math.min(6.65,.56*battery);}
    private static double clip(double x,double lo,double hi){return Math.max(lo,Math.min(hi,x));}
    public double update(double filtered,double battery,double dt){
        if(!Double.isFinite(filtered)||!Double.isFinite(battery)||battery<11.5||battery>16||!Double.isFinite(dt)||dt<=0||dt>.25)throw new IllegalArgumentException("Invalid control sample");
        double cap=limit(battery),upper=Math.min(cap,appliedV+6*dt),error=TARGET-filtered,candidate=integral;
        if(Math.abs(error)<=150)candidate=clip(integral+.001*error*dt,-cap,cap);
        else if(integral*error<0){double next=integral+.001*error*dt;candidate=integral*next<=0?0:next;}
        double wanted=FF+.0035*error+candidate;
        if((wanted>=0&&wanted<=upper)||(wanted>upper&&error<0)||(wanted<0&&error>0))integral=candidate;
        appliedV=clip(FF+.0035*error+integral,0,upper);
        return appliedV/battery;
    }
}
