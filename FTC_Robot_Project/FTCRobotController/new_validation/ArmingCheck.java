package org.firstinspires.ftc.teamcode;
public final class ArmingCheck {
 public static void main(String[] args){int n=0;
  for(int ms=0;ms<=1010;ms+=10)for(int stage=1;stage<=4;stage++)for(int mask=0;mask<16;mask++){
   boolean rb=(mask&1)!=0,a=(mask&2)!=0,back=(mask&4)!=0,locked=(mask&8)!=0;
   boolean expected=stage<=3&&ms>=50&&ms<=1000&&mask==0;
   if(ShotCalibrationLab.armBlocker(ms,rb,a,back,locked,stage).isEmpty()!=expected)throw new AssertionError("arming");n++;
  }
  for(int a=0;a<=3;a++)for(int b=0;b<=3;b++)for(boolean eligible:new boolean[]{true,false}){
   if(ShotCalibrationLab.setupRetry(eligible,a,b)!=(eligible&&a==0&&b==0))throw new AssertionError("retry");n++;
  }
  System.out.println(n+" arming and setup retry checks passed");
 }
}
