package org.firstinspires.ftc.teamcode;
public final class GuidedCheck {
 public static void main(String[] args){int n=0;
  if(!ShotCalibrationLab.armBlocker(ShotCalibrationLab.DEFAULT_METERED_CAP_MS,false,false,false,false,1).isEmpty())throw new AssertionError("default");n++;
  for(int i=-100;i<=12000;i++){double ms=i/10.;int expected=ms>=45&&ms<1005?(int)Math.round(ms/10)*10:0;if(ShotCalibrationLab.measuredCandidate(ms)!=expected)throw new AssertionError("candidate "+ms);n++;}
  for(double v:new double[]{Double.NaN,Double.POSITIVE_INFINITY,0,11.5,12.399,12.4,12.8,16,16.01}){if(ShotCalibrationLab.batteryBlocker(v).isEmpty()!=(v>=12.4&&v<=16))throw new AssertionError("voltage");n++;}
  System.out.println(n+" guided default, candidate and battery checks passed");
 }
}
