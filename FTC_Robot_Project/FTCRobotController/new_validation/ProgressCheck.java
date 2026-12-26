package org.firstinspires.ftc.teamcode;
public final class ProgressCheck {public static void main(String[] args){int checks=0;for(int stage=0;stage<=4;stage++)for(int exits=-1;exits<=3;exits++)for(int completed=0;completed<=3;completed++)for(int m=0;m<8;m++){
 boolean issue=(m&1)!=0,saved=(m&2)!=0,ok=(m&4)!=0;int n=stage==3?3:1;
 boolean expect=stage>=1&&stage<=3&&exits==n&&completed==n&&m==6;
 if(ShotCalibrationLab.advance(stage,exits,issue,saved,ok,completed)!=expect)throw new AssertionError("advance");checks++;}
 System.out.println(checks+" progression gate checks passed");}}
