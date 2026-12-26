package org.firstinspires.ftc.teamcode;
import com.acmerobotics.roadrunner.*; import com.qualcomm.robotcore.hardware.*;
public class MecanumDrive {
 public interface Localizer {Pose2d getPose(); void setPose(Pose2d p);}
 public Localizer localizer; public final LazyImu lazyImu=new LazyImu();
 public static class LazyImu {public IMU get(){return null;}}
 public MecanumDrive(HardwareMap map,Pose2d p,boolean pods){localizer=new Localizer(){Pose2d pose=p; public Pose2d getPose(){return pose;}public void setPose(Pose2d x){pose=x;}};}
 public void updatePoseEstimate(){}
}
