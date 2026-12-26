package org.firstinspires.ftc.teamcode.advanced;
public final class CalibrationCheck {
 static int checks;static void check(boolean b){checks++;if(!b)throw new AssertionError("check "+checks);}
 static void rejects(Runnable r){boolean b=false;try{r.run();}catch(IllegalArgumentException e){b=true;}check(b);}
 public static void main(String[] args){
  rejects(()->new ShotCalibrationSequence(0,20.5,60,1,false));rejects(()->new ShotCalibrationSequence(1001,20.5,60,1,false));rejects(()->new ShotCalibrationSequence(100,21,60,1,false));rejects(()->new ShotCalibrationSequence(100,20,60,3,true));rejects(()->new ShotCalibrationSequence(100,20,80,1,false));
  for(int ms=50;ms<=1000;ms+=10)for(double dt:new double[]{.02,.045,.063})for(int n:new int[]{1,3}){
   ShotCalibrationSequence s=new ShotCalibrationSequence(ms,20.5,60,n,false);double on=Double.NaN,off=Double.NaN;double prior=0;int pulses=0;boolean entered=false;
   for(int i=0;i<1000&&!s.terminal();i++){double t=i*dt;boolean a=t>=1&&t<1+dt;boolean staged=t>=.1;double rpm=(prior>0&&Double.isFinite(on)&&t-on<.12)?2100:2250;
    double out=s.step(t,rpm,rpm,true,staged,a,a);
    if(out>0&&prior==0){check(rpm==2250);check(t>=.5);check(!Double.isFinite(off)||t-off>=.5-1e-9);check(a||entered);entered=true;on=t+.001;s.acknowledgeOn(on);pulses++;}
    if(out==0&&prior>0){check(t-on>=ms/1000.-1e-9);check(t-on<ms/1000.+dt+.001);off=t;}
    check(pulses<=n);check(out==0||out==1);prior=out;
   }
   check(s.state()==ShotCalibrationSequence.State.COMPLETE);check(pulses==n);check(s.completed()==n);
  }
  for(int k=1;k<=100;k++){
    ShotCalibrationSequence s=new ShotCalibrationSequence(1000,20.5,60,1,true);double output=0;for(int i=0;i<=k+70&&!s.terminal();i++){double t=i*.02;boolean a=i>=40&&i<40+k;double out=s.step(t,2250,2250,true,true,i==40,a);if(out==1&&output==0)s.acknowledgeOn(t);if(i>=40+k)check(out==0);output=out;}check(s.completed()==1);check(s.terminal());
  }
  // Held before readiness must not start, missing staged ball must not start, invalid sample aborts.
  ShotCalibrationSequence s=new ShotCalibrationSequence(100,20.5,60,1,false);
  for(int i=0;i<100;i++)check(s.step(i*.04,2250,2250,true,true,i==0,true)==0);check(s.started()==0);
  check(s.step(4,2250,2250,true,false,true,true)==0);check(s.step(4.04,2250,2250,true,true,true,true)==1);s.acknowledgeOn(4.05);check(s.step(4.08,1400,2100,true,true,false,false)==0);check(s.state()==ShotCalibrationSequence.State.ABORT);check(s.completed()==0);check(s.step(4.12,2250,2250,true,true,true,true)==0);
  for(int fault=0;fault<4;fault++){s=new ShotCalibrationSequence(100,20.5,60,1,false);for(int i=0;i<20;i++)s.step(i*.04,2250,2250,true,true,false,false);check(s.step(.8,2250,2250,true,true,true,true)==1);s.acknowledgeOn(.801);check(s.step(fault==0?1.2:.84,fault==1?Double.NaN:2250,2250,fault!=2,true,false,false)==(fault==3?1:0));if(fault!=3)check(s.state()==ShotCalibrationSequence.State.ABORT);}
  System.out.println(checks+" calibration scheduler assertions passed");
 }
}
