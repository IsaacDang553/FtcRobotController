package org.firstinspires.ftc.teamcode.advanced;

/** Read-only trailing-window least-squares estimate. Not a readiness or safety gate. */
public final class EncoderSlopeEstimate {
    private static final int CAPACITY=64;
    private final double[] times=new double[CAPACITY];
    private final long[] counts=new long[CAPACITY];
    private int size=0, head=0, previous;
    private long unwrapped=0;
    private double last=Double.NaN;
    public void reset(){size=0;head=0;unwrapped=0;last=Double.NaN;}
    public double update(double t,int count){
        if(!Double.isFinite(t)) {reset();return Double.NaN;}
        if(size>0&&(t<=last||t-last>.25))reset();
        if(size>0)unwrapped+=(int)(count-previous); // signed 32-bit wrap
        previous=count;last=t;
        if(size==CAPACITY){head=(head+1)%CAPACITY;size--;}
        int idx=(head+size)%CAPACITY;times[idx]=t;counts[idx]=unwrapped;size++;
        while(size>1&&t-times[head]>.30){head=(head+1)%CAPACITY;size--;}
        if(size<3||t-times[head]<.20)return Double.NaN;
        double sx=0,sy=0,sxx=0,sxy=0;
        long origin=counts[head];
        for(int i=0;i<size;i++){
            int j=(head+i)%CAPACITY;double x=times[j]-t,y=counts[j]-origin;
            sx+=x;sy+=y;sxx+=x*x;sxy+=x*y;
        }
        double den=sxx-sx*sx/size;
        if(den<=1e-12)return Double.NaN;
        return (sxy-sx*sy/size)/den*60.0/28.0;
    }
}
