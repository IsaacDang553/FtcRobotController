package org.firstinspires.ftc.teamcode.advanced;
public class RecoveryCheck {
 public static void main(String[] args){
  double[][] plants={{431.33,1.238,2.523},{420.714,1.0632,2.674},{465.742,1.41284,2.7846},{370.63,4.57653-1500/370.63,2.4355},{419.724,1.1015,2.6006}};
  int checks=0, cases=0, baselines=0, passed=0, guard=0;double minTime=99,maxTime=0,minDrop=999,maxDrop=0;
  for(double battery:new double[]{11.7,12.1,12.5,13.2})for(double[] p:plants)for(double dt:new double[]{.04,.05,.065}){
   cases++; FlywheelRecoveryPI c=new FlywheelRecoveryPI(); FlywheelRecoveryLab.Recovery r=new FlywheelRecoveryLab.Recovery();
   double rpm=0,filter=0,stable=0,u=0,last=0;boolean hit=false,baseline=false;
   for(double t=0;t<20.5-1e-9;t+=dt){
    double q=60.0/28/dt,raw=Math.round(rpm/q)*q;filter+=(raw-filter)*(1-Math.exp(-dt/.12));
    if(raw>=2350){guard++;hit=true;break;}
    boolean pulse=t>=12&&t<12.5;
    if(t>=12&&!r.pulseStarted){if(!r.beginPulse(stable>=.5&&Math.abs(filter-2250)<=60&&Math.abs(raw-2250)<=100,u,filter))break;baselines++;baseline=true;stable=0;}
    stable=!pulse&&Math.abs(filter-2250)<=60&&Math.abs(raw-2250)<=100?stable+dt:0;
    r.observe(t,filter,stable>=.5);
    if(pulse){u=Math.min(r.pulseDuty,FlywheelRecoveryPI.limit(2250,battery)/battery);c.trackReducedOutput(u,battery);}else u=c.update(2250,filter,battery,dt);
    if(!Double.isFinite(u)||u<0||u>.56+1e-8||u*battery>6.65+1e-6||u*battery-last>6*dt+1e-7)throw new AssertionError("bound");
    last=u*battery;checks++;double eq=p[0]*Math.max(0,u*battery-p[1]);rpm=eq+(rpm-eq)*Math.exp(-dt/p[2]);
   }
   if(!hit&&baseline&&r.passed(stable>=.5)){passed++;minTime=Math.min(minTime,r.firstRecovered);maxTime=Math.max(maxTime,r.firstRecovered);double drop=r.baselineRPM-r.minimumFiltered;minDrop=Math.min(minDrop,drop);maxDrop=Math.max(maxDrop,drop);}
  }
  System.out.printf("Cases %d; baseline eligible %d; passed %d; modeled guard hits %d; bounds checks %d%n",cases,baselines,passed,guard,checks);
  System.out.printf("Passed recovery time %.2f-%.2f s; filtered dip %.1f-%.1f RPM%n",minTime,maxTime,minDrop,maxDrop);
  FlywheelRecoveryLab.Recovery r=new FlywheelRecoveryLab.Recovery();
  if(r.beginPulse(false,.5,2250)||r.passed(true))throw new AssertionError();
  if(!r.beginPulse(true,.5,2250)||Math.abs(r.pulseDuty-.35)>1e-9||r.beginPulse(true,.5,2250))throw new AssertionError();
  r.observe(12.3,2150,true);if(r.passed(true))throw new AssertionError();
  r.observe(13,2150,false);if(r.passed(true))throw new AssertionError();
  r.observe(14,2240,true);if(!r.passed(true)||r.passed(false)||r.minimumFiltered!=2150||r.firstRecovered!=1.5)throw new AssertionError();
  System.out.println("Recovery phase and gating checks passed");
 }
}
