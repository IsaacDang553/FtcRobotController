package org.firstinspires.ftc.teamcode;
public final class DirectStartCheck {
 public static void main(String[] args){int n=0;
  for(int stage=1;stage<=4;stage++)for(int ms=0;ms<=1010;ms+=10)for(int m=0;m<8;m++)for(double v:new double[]{Double.NaN,11.5,12.399,12.4,13,16,16.01}){
   boolean a=(m&1)!=0,b=(m&2)!=0,locked=(m&4)!=0;
   boolean expected=stage<=3&&ms>=50&&ms<=1000&&m==0&&v>=12.4&&v<=16;
   if(ShotCalibrationLab.startBlocker(ms,a,b,locked,stage,v).isEmpty()!=expected)throw new AssertionError("start gate");n++;
  }
  for(int mask=0;mask<4;mask++){boolean rb=(mask&1)!=0,last=(mask&2)!=0;if(ShotCalibrationLab.freshRB(rb,last)!=(mask==1))throw new AssertionError("RB edge");n++;}
  if(!ShotCalibrationLab.startBlocker(1000,false,false,false,1,12.8).isEmpty())throw new AssertionError("default cap");n++;
  for(int a=0;a<=3;a++)for(int b=0;b<=3;b++)for(boolean eligible:new boolean[]{true,false}){if(ShotCalibrationLab.setupRetry(eligible,a,b)!=(eligible&&a==0&&b==0))throw new AssertionError("retry");n++;}
  for(int i=-100;i<=12000;i++){double ms=i/10.;int expected=ms>=45&&ms<1005?(int)Math.round(ms/10)*10:0;if(ShotCalibrationLab.measuredCandidate(ms)!=expected)throw new AssertionError("candidate");n++;}
  System.out.println(n+" direct-start, fresh-RB, candidate and retry checks passed");
 }
}
