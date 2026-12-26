package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
public class PoseLifecycleCheck {
 static int n=0;
 static void check(boolean b){if(!b)throw new AssertionError("check "+n);n++;}
 static void rejects(Runnable f){boolean threw=false;try{f.run();}catch(IllegalStateException e){threw=true;}check(threw);}
 public static void main(String[] a){
 LinearOpMode op=new LinearOpMode(),next=new LinearOpMode();
 Pose2d origin=FieldOdometry.pose(0,0,0),moved=FieldOdometry.pose(6,1,10),other=FieldOdometry.pose(20,30,90);
 check(!FieldOdometry.isInitialized(op));FieldOdometry.initialize(op,origin);MecanumDrive d=FieldOdometry.require(op);
 d.localizer.setPose(moved);FieldOdometry.initialize(op,origin);
 check(FieldOdometry.require(op)==d);check(FieldOdometry.sample(op)==moved);
 rejects(()->FieldOdometry.initialize(op,other));check(FieldOdometry.sample(op)==moved);
 FieldOdometry.reset(op,other);check(FieldOdometry.require(op)==d);check(FieldOdometry.sample(op)==other);
 FieldOdometry.initialize(op,other);check(FieldOdometry.sample(op)==other);
 FieldOdometry.invalidate(op);rejects(()->FieldOdometry.initialize(op,other));rejects(()->FieldOdometry.sample(op));
 FieldOdometry.reset(op,origin);check(FieldOdometry.require(op)!=d);check(FieldOdometry.sample(op)==origin);
 check(!FieldOdometry.isInitialized(next));FieldOdometry.reset(next,other);check(FieldOdometry.sample(next)==other);
 next.active=false;rejects(()->FieldOdometry.initialize(next,other));
 System.out.println(n+" mock lifecycle checks passed");
 }
}
