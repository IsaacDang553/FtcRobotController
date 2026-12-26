import org.firstinspires.ftc.teamcode.advanced.VoltageHoldPI;
public class VoltageHoldCheck {
 static int n;static void check(boolean b){if(!b)throw new AssertionError(n);n++;}
 public static void main(String[] args){
 for(double v=11.5;v<=16;v+=.05){VoltageHoldPI p=new VoltageHoldPI();double r=0,last=0;
 for(int i=0;i<1000;i++){double supply=v+(i>=500?.0:Math.min(.2,16-v));double out=p.update(r,supply,.02);check(Double.isFinite(out)&&out>=0&&out<=.56+1e-10&&out*supply<=6.65+1e-10);check(out*supply<=last+.12+1e-10);last=out*supply;r+=.02*(420.71446446*Math.max(0,last-1.06319777)-r)/2.67401069;}
 }
 VoltageHoldPI a=new VoltageHoldPI(),b=new VoltageHoldPI();double hi=0,lo=0;for(int i=0;i<100;i++){hi=a.update(2250,13,.02);lo=b.update(2250,12,.02);}check(lo>hi);check(Math.abs(hi*13-lo*12)<1e-10);check(Math.abs(hi*13-VoltageHoldPI.FF)<1e-10);
 System.out.println(n+" pure controller voltage compensation, power envelope and slew assertions passed");
 }
}
