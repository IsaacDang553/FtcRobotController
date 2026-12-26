package org.firstinspires.ftc.teamcode;
public class RapidCheck {
 public static void main(String[] args){int n=0;
  for(int p=-1;p<=2;p++)for(int k=-10;k<=220;k++)for(int m=0;m<16;m++){
   double t=k/10.;boolean held=(m&1)!=0,a=(m&2)!=0,c=(m&4)!=0,b=(m&8)!=0;
   boolean expected=held&&a&&!c&&(p==0&&b&&k>=120&&k<140||p==1&&k>=20&&k<50);
   if(RapidIntegrationLab.authorize(p,t,held,a,c,b)!=expected)throw new AssertionError("authorization");n++;
  }
  for(int m=0;m<8;m++)for(String status:new String[]{"Duration reached","Duration reached - not ready","Stopped: requested","Abort: timing guard","Duration reached; close failed"}){boolean x=RapidIntegrationLab.pass((m&1)!=0,(m&2)!=0,(m&4)!=0,status);if(x!=(m==7&&status.equals("Duration reached")))throw new AssertionError("pass");n++;}
  if(RapidIntegrationLab.duration(0)!=20.5||RapidIntegrationLab.duration(1)!=17||RapidIntegrationLab.window(0,Double.NaN)||RapidIntegrationLab.window(1,Double.POSITIVE_INFINITY))throw new AssertionError("bounds");n+=4;
  System.out.println(n+" rapid authorization, terminal status and timing checks passed");
 }
}
