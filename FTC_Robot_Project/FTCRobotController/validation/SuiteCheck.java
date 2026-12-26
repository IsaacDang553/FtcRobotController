package org.firstinspires.ftc.teamcode.advanced;
public final class SuiteCheck {
 static int checks=0; static void test(boolean v){checks++;if(!v)throw new AssertionError("check "+checks);}
 public static void main(String[] args){
  for(int i=0;i<6;i++)for(int k=-10;k<=270;k++)for(double stick:new double[]{-1,-.5,-.49,0,1,Double.NaN})for(boolean rb:new boolean[]{true,false})for(boolean auth:new boolean[]{true,false}){
   double t=k/10.;double power=NoBallSuiteLab.driveCommand(i,t,stick,rb,auth);
   boolean permitted=rb&&(i==1||i==2||i==3||i==4)&&(i<3||auth)&&stick<=-.5&&t>=(i<3?2:12)&&t<(i<3?4:14);
   test(power==(permitted?.2:0));
  }
  NoBallSuiteLab.Progress p=new NoBallSuiteLab.Progress();
  for(int i=0;i<6;i++){for(int j=0;j<7;j++){p.record((j&1)!=0,(j&2)!=0,(j&4)!=0);test(p.count()==i);}p.record(true,true,true);test(p.count()==i+1);}test(p.done());p.record(true,true,true);test(p.count()==6);
  for(double v=11.5;v<=16;v+=.05)for(double dt:new double[]{.04,.05,.065}){
    NoBallSuitePI pi=new NoBallSuitePI(.03231);double rpm=0,f=0,last=0;double pulse=0;
    for(double t=0;t<20.5;t+=dt){double u;if(t>=12&&t<12.5){if(pulse==0)pulse=.7*last/v;u=Math.min(pulse,NoBallSuitePI.limit(2250,v)/v);pi.trackReducedOutput(u,v);}else{u=pi.update(2250,f,v,dt);test(u*v-last<=6*dt+1e-7);}test(Double.isFinite(u)&&u>=0&&u<=.56+1e-9&&u*v<=6.65+1e-9);last=u*v;double eq=420.714*Math.max(0,u*v-1.0632);rpm=eq+(rpm-eq)*Math.exp(-dt/2.674);f+=(rpm-f)*(1-Math.exp(-dt/.12));}
    test(Math.abs(NoBallPlanning.voltageHeadroom(v,6.52)-(Math.min(6.65,.56*v)-6.52))<1e-9);
  }
  test(NoBallPlanning.estimatedSaving(4,8.5,9)==3.5);test(NoBallPlanning.latestStart(10,9,2)==-1);
  System.out.println(checks+" bounds, progression, pulse-slew and timing calculations passed");
 }
}
