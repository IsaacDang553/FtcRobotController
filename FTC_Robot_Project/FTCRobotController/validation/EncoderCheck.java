import org.firstinspires.ftc.teamcode.advanced.EncoderSlopeEstimate;
import java.util.Random;
public class EncoderCheck {
 public static void main(String[] args){
  int checks=0; double worst=0; Random r=new Random(89);
  for(int speed:new int[]{0,1500,1800,2000,2250,-2250})for(int seed=0;seed<20;seed++){
   EncoderSlopeEstimate est=new EncoderSlopeEstimate(); double t=0;
   int base=seed%2==0?Integer.MAX_VALUE-10:Integer.MIN_VALUE+10;
   for(int i=0;i<200;i++){
    t+=.035+r.nextDouble()*.025;
    int c=base+(int)Math.round(speed*28*t/60);
    double y=est.update(t,c);
    if(t>.4){double error=Math.abs(y-speed);worst=Math.max(worst,error);if(!Double.isFinite(y)||error>15)throw new AssertionError("constant speed error "+error);checks++;}
   }
  }
  EncoderSlopeEstimate e=new EncoderSlopeEstimate();
  if(!Double.isNaN(e.update(1,0))||!Double.isNaN(e.update(1.1,3))||!Double.isNaN(e.update(1.1,4))||!Double.isNaN(e.update(1.5,10))||!Double.isNaN(e.update(Double.NaN,5)))throw new AssertionError("invalid window");checks+=5;
  System.out.printf("%d checks passed; worst constant-speed error %.3f RPM (synthetic rounded counts)%n",checks,worst);
 }
}
