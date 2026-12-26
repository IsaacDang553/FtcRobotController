package org.firstinspires.ftc.teamcode.lab;

/** Scalar inputs only. Three predictions from one previous interval. No SDK dependencies. */
public final class ShadowBank {
    private static final double K=558.4058574130912, V0=2.0128638921054613, TAU=2.584878249766844, T=.55;
    private final Filter single=new Filter(false),split=new Filter(true);
    private boolean initialized;
    private double previous,last;
    public double predicted,singlePrediction,splitPrediction,slow,fast,sd,filtered;
    public void observe(double time,double rpm,double applied){
        if(!Double.isFinite(time)||!Double.isFinite(rpm)||!Double.isFinite(applied)||time<0||
                (initialized&&time<=last))throw new IllegalArgumentException("Bad shadow input");
        if(!initialized){
            initialized=true;single.x=split.x=rpm;
            predicted=singlePrediction=splitPrediction=sd=Double.NaN;
        }else{
            double h=time-last,a=Math.exp(-h/TAU),l=Math.exp(-h/T);
            double forcing=(1-a)*K*Math.max(0,applied-V0);
            predicted=a*previous+forcing;
            singlePrediction=single.step(h,a,l,forcing,rpm);
            splitPrediction=split.step(h,a,l,forcing,rpm);
            sd=Math.sqrt(split.variance);
        }
        filtered=split.x;slow=split.b;fast=split.d;
        previous=rpm;last=time;
    }
    private static final class Filter {
        final boolean two;
        double x,b,d,variance;
        // Symmetric covariance, upper triangle in row order.
        double xx=169,xb,xd,bb=3600,bd,dd;
        Filter(boolean two){this.two=two;}
        double step(double h,double a,double l,double forcing,double measurement){
            double j=1-a,c=two?T*(a-l)/(TAU-T):0;
            double prediction=a*x+j*b+c*d+forcing;
            double p=a*xb+j*bb+c*bd,q=a*xd+j*bd+c*dd;
            double r=a*(a*xx+j*xb+c*xd)+j*p+c*q+400*h;
            q*=l;
            variance=r+169;
            double innovation=(measurement-prediction)/variance;
            x=prediction+r*innovation;
            b+=p*innovation;
            d=l*d+q*innovation;
            xx=r*169/variance; xb=p*169/variance; xd=q*169/variance;
            bb+=(two?9:225)*h-p*p/variance;
            bd=l*bd-p*q/variance;
            dd=l*l*dd+(two?90000*h:0)-q*q/variance;
            return prediction;
        }
    }
}
