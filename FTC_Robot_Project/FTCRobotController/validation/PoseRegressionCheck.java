package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.Pose2d;
public class PoseRegressionCheck {
 static void near(double a,double b){if(Math.abs(a-b)>1e-8)throw new AssertionError(a+" != "+b);}
 public static void main(String[] args){int n=0;
 for(int angle=-180;angle<=180;angle+=5)for(int x=-30;x<=30;x+=3)for(int y=-30;y<=30;y+=3){
 double h=Math.toRadians(angle), dx=6*Math.cos(h)-.25*Math.sin(h),dy=6*Math.sin(h)+.25*Math.cos(h);
 Pose2d a=new Pose2d(x,y,h),b=new Pose2d(x+dx,y+dy,h+Math.toRadians(2));
 double[] q=RapidIntegrationLab.relativePose(a,b);near(q[0],6);near(q[1],.25);near(q[2],2);n+=3;
 if(!FieldOdometry.sameOrigin(a,new Pose2d(x,y,h+2*Math.PI))||FieldOdometry.sameOrigin(a,b))throw new AssertionError("origin");n+=2;
 }
 System.out.println(n+" coordinate-frame and origin checks passed");
 }
}
