package org.firstinspires.ftc.teamcode;
public final class CalibratedDynamicsCheck {
    static int n;
    static void check(boolean ok){n++;if(!ok)throw new AssertionError("check "+n);}
    static void near(double a,double b){check(Math.abs(a-b)<1e-6);}
    public static void main(String[] args){
        double[] floors={.19,.24,.21,.24,.17,.23,.21,.24};
        for(int i=0;i<8;i++){double a=i*Math.PI/4;near(CalibratedDynamics.directionFloor(Math.cos(a),Math.sin(a)),floors[i]);}
        near(CalibratedDynamics.directionFloor(Math.cos(Math.PI/8),Math.sin(Math.PI/8)),.215);
        for(int i=-360;i<=360;i++){
            double a=Math.toRadians(i);double floor=CalibratedDynamics.directionFloor(Math.cos(a),Math.sin(a));check(floor>=.17-1e-9&&floor<=.24+1e-9);
            double last=0;for(int v=0;v<=40;v++){double d=CalibratedDynamics.translationCutoff(v,Math.cos(a),Math.sin(a));check(d>=last-1e-9&&d<=2);last=d;}
        }
        for(int sign:new int[]{-1,1}){double last=0;for(int w=0;w<=180;w++){double d=CalibratedDynamics.turnCutoff(w,sign);check(d>=last-1e-9&&d<=3);last=d;}}
        near(CalibratedDynamics.pulseSpeed(.14,false),4.963);near(CalibratedDynamics.pulseSpeed(.32,true),14.015);near(CalibratedDynamics.pulseSpeed(.17,false),(4.963+8.795)/2);
        check(Double.isNaN(CalibratedDynamics.pulseSpeed(.5,false)));check(Double.isNaN(CalibratedDynamics.pulseSpeed(.1,true)));
        CalibratedDynamics.SpeedWindow w=new CalibratedDynamics.SpeedWindow();w.update(.02,.02);check(!w.valid());w.update(.1,1);check(w.valid());near(w.speed(),10);w.update(.12,1.2);near(w.speed(),10);w.update(.5,5);check(!w.valid());w.update(.6,6);check(w.valid());near(w.speed(),10);
        AdaptiveTranslation a=new AdaptiveTranslation();a.setVoltage(12.5);near(a.requested(1,1,0,true),.19);near(a.requested(1,-1,0,true),.17);near(a.requested(1,0,1,false),.21);
        for(int k=1;k<=12;k++)a.observe(k*.31,0,3,.19,.35);near(a.boost(),.06);check(a.requested(1,1,0,true)<=.35);a.observe(4.1,2,1,.25,.35);check(a.boost()<.06);
        System.out.println(n+" numerical assertions passed");
    }
}
