package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.teamcode.advanced.FollowupSequence;
public final class FollowupCheck {
 static int n=0; static void check(boolean b){n++;if(!b)throw new AssertionError("Assertion "+n);}
 static void sim(int stage,int ms,int dtms,int tolerance,boolean allowDrive,boolean release,boolean staged,boolean severe){
  FollowupSequence q=new FollowupSequence(stage,ms,20.5,tolerance);double last=0;int off=0,on=0;double offAt=-1,startedAt=-1;boolean releaseSeen=false;
  for(int i=dtms;i<20500;i+=dtms){double t=i/1000.;boolean gate=stage!=2||allowDrive&&t>=4.5;boolean trig=stage==3?false:!(stage==1&&release&&off==1&&t-offAt<1.0);if(!trig&&off==1)releaseSeen=true;
   double raw=severe&&q.state()==FollowupSequence.State.FEED?1400:2250;double cmd=q.step(t,raw,raw,true,staged,trig,gate);
   if(cmd==1&&last==0){check(gate&&staged&&raw==2250);check(t>=.5);if(stage!=3)check(trig);if(on>0)check(t-offAt>=.5);if(stage==1&&on>0)check(releaseSeen&&release);q.acknowledgeOn(t+.001);startedAt=t+.001;on++;}
   if(cmd==0&&last==1&&!q.terminal()){check(t-startedAt>=ms/1000.);q.acknowledgeOff(t+.001);offAt=t+.001;off++;}
   if(q.terminal())break;last=cmd;
  }
  if(staged&&(stage!=2||allowDrive)&&!severe&&(stage!=1||release)){check(q.state()==FollowupSequence.State.COMPLETE);check(q.completed()==(stage==3?3:stage==1?2:1));}
  else if(!staged||stage==2&&!allowDrive)check(on==0);else if(severe)check(q.state()==FollowupSequence.State.ABORT);else if(stage==1&&!release)check(on==1);
 }
 public static void main(String[] args){
  for(int st=1;st<=3;st++)for(int ms=50;ms<=1000;ms+=50)for(int dt:new int[]{20,35,45,70,100})for(int tol:new int[]{30,40,50,60}){sim(st,ms,dt,tol,true,true,true,false);sim(st,ms,dt,tol,true,false,true,false);sim(st,ms,dt,tol,false,true,true,false);sim(st,ms,dt,tol,true,true,false,false);sim(st,ms,dt,tol,true,true,true,true);}
  for(int stage=0;stage<=4;stage++)for(int k=-10;k<=220;k++)for(double stick:new double[]{-1,-.5,-.49,0,1,Double.NaN})for(boolean held:new boolean[]{false,true})check(FollowupSequence.driveCommand(stage,k/10.,stick,held)==(stage==2&&held&&stick<=-.5&&k>=20&&k<40?.20:0));
  for(int stage=0;stage<=4;stage++)for(int exits=-1;exits<=4;exits++)for(int complete=0;complete<=4;complete++)for(int mask=0;mask<8;mask++){int expected=stage==3?3:stage==1?2:1;check(ShootingFollowupLab.advance(stage,exits,(mask&1)!=0,(mask&2)!=0,(mask&4)!=0,complete)==(stage>=1&&stage<=3&&exits==expected&&complete==expected&&mask==6));}
  for(int i=0;i<3;i++){FollowupSequence q=new FollowupSequence(3,100,1.0,60);check(q.step(.1,2250,2250,true,true,false,true)==0);check(q.step(.2,2250,2250,false,true,false,true)==0);check(q.terminal());check(q.step(.3,2250,2250,true,true,true,true)==0);}
  FollowupSequence q=new FollowupSequence(3,1000,1,60);for(int i=1;i<20;i++)check(q.step(i*.05,2250,2250,true,true,true,true)==0);check(q.started()==0);
  System.out.println(n+" follow-up scheduler, trigger, timing, drive and progression assertions passed");
 }
}
