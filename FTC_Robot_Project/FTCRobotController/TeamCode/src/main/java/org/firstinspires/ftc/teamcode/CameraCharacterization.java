package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.advanced.AdvancedSettings;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;
import org.firstinspires.ftc.vision.apriltag.AprilTagSingleDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import java.util.List;

/** Passive camera test; never opens or commands any motor. */
@TeleOp(name="V6.8 - Camera Lab",group="Diagnostics")
public final class CameraCharacterization extends LinearOpMode {
    @Override public void runOpMode() {
        VisionPortal portal=null; String result="Finished"; String filename="Not created";
        try {
            WebcamName camera=hardwareMap.get(WebcamName.class,AdvancedSettings.WEBCAM.trim());
            AprilTagProcessor processor=new AprilTagProcessor.Builder().setOutputUnits(DistanceUnit.INCH,AngleUnit.DEGREES).build();
            portal=new VisionPortal.Builder().setCamera(camera).addProcessor(processor).build();
            telemetry.addLine("Place stationary robot at measured range/angle to official tag. START records 10 s; BACK stops.");
            telemetry.addData("Camera",AdvancedSettings.WEBCAM);telemetry.update();waitForStart();
            if(!opModeIsActive())return;
            try(LabCsv log=new LabCsv("CameraLab","elapsed_s,event,tag_id_or_cluster,frame_ns,frame_age_ms,x_in,y_in,z_in,range_in,bearing_deg,elevation_deg,yaw_deg,pitch_deg,roll_deg,decision_margin")){
                filename=log.file.getName();long start=System.nanoTime();int frames=0,hits=0;
                while(opModeIsActive()&&!gamepad1.back&&(System.nanoTime()-start)<10_000_000_000L){
                    List<AprilTagDetection> ds=processor.getFreshDetections();long now=System.nanoTime();double t=(now-start)*1e-9;
                    if(ds!=null){frames++;if(ds.isEmpty())log.row(t,"empty_frame");
                        for(AprilTagDetection d:ds){hits++;
                            Object id=null; double margin=Double.NaN;
                            if(d instanceof AprilTagSingleDetection){AprilTagSingleDetection tag=(AprilTagSingleDetection)d;id=tag.id;margin=tag.decisionMargin;}
                            else if(d instanceof AprilTagClusterDetection){AprilTagClusterDetection group=(AprilTagClusterDetection)d;id=group.metadata==null?"cluster":group.metadata.name;}
                            if(d.ftcPose==null)log.row(t,"unknown_pose",id,d.frameAcquisitionNanoTime,(now-d.frameAcquisitionNanoTime)*1e-6);
                            else log.row(t,"detection",id,d.frameAcquisitionNanoTime,(now-d.frameAcquisitionNanoTime)*1e-6,d.ftcPose.x,d.ftcPose.y,d.ftcPose.z,d.ftcPose.range,d.ftcPose.bearing,d.ftcPose.elevation,d.ftcPose.yaw,d.ftcPose.pitch,d.ftcPose.roll,margin);}
                    }
                    telemetry.addData("Camera state",portal.getCameraState());telemetry.addData("Frames / detections",frames+" / "+hits);telemetry.addData("CSV",filename);telemetry.update();sleep(30);
                }
                log.flush();result="Frames / detections: "+frames+" / "+hits;
            }
        }catch(Exception e){result="Abort: "+e.getMessage();}finally{if(portal!=null)portal.close();}
        while(opModeIsActive()){telemetry.addData("Result",result);telemetry.addData("CSV",filename);telemetry.addLine("Record actual camera-to-tag geometry and lighting. STOP to repeat.");telemetry.update();sleep(100);}
    }
}
