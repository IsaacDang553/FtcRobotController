import org.firstinspires.ftc.teamcode.advanced.HomeLabVoltageController;
public class ControllerCheck {
 static int checks; static void check(boolean v){checks++;if(!v)throw new AssertionError("check "+checks);}
 public static void main(String[] args){
  for(double v=11.5;v<=16;v+=.25){
   HomeLabVoltageController c=new HomeLabVoltageController();double last=0;
   for(int i=0;i<100;i++){double u=c.update(0,0,v,.1)*v;check(u>=0&&u<=HomeLabVoltageController.limit(v)+1e-9&&u-last<=.60000001);last=u;}
   double u=c.update(2314.286,2280,v,.1)*v;check(u<=6.65-.012*(2314.286-2250)+1e-9);check(u<last);
   for(double bad:new double[]{2350,2357,Double.NaN}){try{c.update(bad,2250,v,.1);throw new AssertionError("overspeed allowed");}catch(IllegalArgumentException ok){checks++;}}
  }
  double peak=0;int scenarios=0,readyCases=0;
  // Approximate first-order plant; equilibrium voltage varied around the data fit.
  for(double eq:new double[]{5.8,6.0,6.2424,6.4})for(double tau:new double[]{2.3,2.68,3.2})for(double bat:new double[]{12.4,13,13.5})for(double dt:new double[]{.08,.11,.15}){
   HomeLabVoltageController c=new HomeLabVoltageController();double x=0,f=0,u=0,t=0,max=0,steady=0;boolean ready=false;
   while(t<20.5){t+=dt; x=Math.max(0,x+(2250+(u-eq)*685-x)*(1-Math.exp(-dt/tau))); if(t>=10&&t-dt<10)x=Math.max(0,x-120);if(t>=14&&t-dt<14)x=Math.max(0,x-120);double raw=Math.round(x/(300.0/7))*(300.0/7);f+=(raw-f)*(1-Math.exp(-dt/.12));max=Math.max(max,raw);check(raw<2350);u=c.update(raw,f,bat,dt)*bat;check(u>=0&&u<=HomeLabVoltageController.limit(bat)+1e-9);if(Math.abs(raw-2250)<=100&&Math.abs(f-2250)<=60){steady+=dt;if(steady>=.5)ready=true;}else steady=0;}
   if(ready)readyCases++;peak=Math.max(peak,max);scenarios++;
  }
  System.out.printf("%d assertions; %d simulated cases, %d reached readiness, maximum quantized RPM %.1f%n",checks,scenarios,readyCases,peak);
 }
}
