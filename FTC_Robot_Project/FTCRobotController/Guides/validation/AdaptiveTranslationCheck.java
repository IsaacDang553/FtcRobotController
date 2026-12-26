package org.firstinspires.ftc.teamcode;
import java.lang.reflect.Method;
import com.acmerobotics.roadrunner.PoseVelocity2d;
public class AdaptiveTranslationCheck {
    static int count;
    static void check(boolean yes, String message) { if (!yes) throw new AssertionError(message); count++; }
    static void near(double expected, double value) { check(Double.isFinite(value) && Math.abs(expected-value)<1e-8, expected+" != "+value); }
    public static void main(String[] args) throws Exception {
        near(1, AdaptiveTranslation.voltageScale(Double.NaN));
        near(1, AdaptiveTranslation.voltageScale(0));
        near(1, AdaptiveTranslation.voltageScale(20));
        near(1, AdaptiveTranslation.voltageScale(12.5));
        near(1.15, AdaptiveTranslation.voltageScale(9));
        near(.9, AdaptiveTranslation.voltageScale(16));
        near(.18, AdaptiveTranslation.directionFloor(1,0));
        near(.18, AdaptiveTranslation.directionFloor(-1,0));
        near(.24, AdaptiveTranslation.directionFloor(0,1));
        near(.24, AdaptiveTranslation.directionFloor(0,-1));
        near(.18+.06/Math.sqrt(2), AdaptiveTranslation.directionFloor(1,1));
        AdaptiveTranslation a=new AdaptiveTranslation(); a.setVoltage(12.23);
        near(.18*12.5/12.23, a.requested(1.24,1,0,true));
        near(.4, a.brakeMargin(.4));
        a.observe(.31, 10.76, 1.24, .18,.35); // establish first measured window
        a.observe(.62, 10.76, 1.24, .18,.35);
        near(.02,a.boost());
        a.observe(.93, 10.76, 1.24, .20,.35); near(.04,a.boost());
        a.observe(1.24, 10.76, 1.24, .22,.35); near(.06,a.boost());
        a.observe(1.55, 10.76, 1.24, .24,.35); near(.06,a.boost());
        a.observe(1.86,11.10,.90,.24,.35); near(.04,a.boost());
        a.observe(2.17,11.40,.60,.24,.35); near(.02,a.boost());
        a.observe(2.48,11.40,.60,.24,.35); near(0,a.boost());
        check(a.brakeMargin(.4)<=.65,"brake margin max");
        check(a.brakeMargin(.6)<=.7,"strafe margin max");
        AdaptiveTranslation b=new AdaptiveTranslation(); b.setVoltage(12.5);
        b.observe(.31,0,12,.18,.35); near(0,b.boost());
        b.observe(.62,0,4,.05,.35); near(0,b.boost());
        b.observe(.93,0,4,.15,.15); near(0,b.boost());
        b.observe(1.24,-1,4,.18,.35); near(0,b.boost());
        b.observe(1.55,-1,.5,.18,.35); near(0,b.boost());
        near(0,new AdaptiveTranslation().boost());
        Method translation=OdometryMotion.class.getDeclaredMethod("translation",double.class,double.class,double.class,double.class,double.class,double.class);
        translation.setAccessible(true);
        for(double limit:new double[]{.05,.15,.35,.75,1}) for(int angle=0;angle<360;angle+=15) {
            double r=Math.toRadians(angle);
            double requested=Math.min(limit,a.requested(1.24,Math.cos(r),Math.sin(r),false));
            PoseVelocity2d c=(PoseVelocity2d)translation.invoke(null,0.,Math.cos(r),Math.sin(r),requested,.06,limit);
            double peak=Math.abs(c.linearVel.x)+Math.abs(c.linearVel.y)+Math.abs(c.angVel);
            check(Double.isFinite(peak)&&peak<=limit+1e-9,"wheel power cap exceeded");
        }
        System.out.println("PASS: "+count+" friction/voltage/recovery/command-cap assertions (no hardware).");
    }
}
