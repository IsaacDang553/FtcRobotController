package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

/** Passive, raw encoder + hub yaw measurement. Never commands nonzero motor power. */
@TeleOp(name="V7.1 - Pose Calibration Lab",group="Diagnostics")
public final class PoseCalibrationLab extends LinearOpMode {
    private static final String[] LABEL={"LEFT 90", "LEFT 90", "RIGHT 90", "RIGHT 90", "LEFT 180", "RIGHT 180", "FORWARD 12", "LEFT STRAFE 12"};
    private static final int[] ANGLE={90,90,-90,-90,180,-180,0,0};
    private int index=0, saved=0; private String file="None",status="Ready";
    private boolean advance=false;
    @Override public void runOpMode(){
        waitForStart();
        boolean rb=gamepad1.right_bumper, x=gamepad1.x, a=gamepad1.a, b=gamepad1.b;
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r){
                if(gamepad1.x&&!x&&advance){index=Math.min(index+1,LABEL.length-1);advance=false;}
                if(gamepad1.a&&!a){index=(index+1)%LABEL.length;advance=false;}
                if(gamepad1.b&&!b){index=Math.floorMod(index-1,LABEL.length);advance=false;}
            }
            if(r&&!rb&&!gamepad1.back){advance=false;trial();}
            rb=gamepad1.right_bumper;x=gamepad1.x;a=gamepad1.a;b=gamepad1.b;
            telemetry.addLine("PASSIVE ONLY: mark robot center and heading. No powered motion.");
            telemetry.addData("Preset",(index+1)+"/"+LABEL.length+" | "+LABEL[index]);
            telemetry.addLine("Hold RB while moving robot by hand; settle, then release RB to save.");
            telemetry.addLine("X next after saved trial | A/B choose preset | RB repeat | BACK abort");
            telemetry.addData("Result",status);telemetry.addData("CSV",file);telemetry.addData("Saved this session",saved);
            telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private void trial(){
        DcMotorEx[] motors=null; DcMotor.ZeroPowerBehavior[] old=new DcMotor.ZeroPowerBehavior[4]; LabCsv log=null;
        status="Initializing";file="None";
        try{
            MecanumDrive drive=FieldOdometry.create(this,new Pose2d(0,0,0));
            motors=new DcMotorEx[]{drive.leftFront,drive.leftBack,drive.rightBack,drive.rightFront};
            for(int i=0;i<4;i++){motors[i].setPower(0);old[i]=motors[i].getZeroPowerBehavior();motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);}
            if(!(drive.localizer instanceof PinpointLocalizer))throw new IllegalStateException("Pinpoint required");
            PinpointLocalizer p=(PinpointLocalizer)drive.localizer;
            if(!held())throw new IllegalStateException("Released during initialization");
            drive.updatePoseEstimate(); Pose2d origin=p.getPose();
            int lastX=p.driver.getEncoderX(),lastY=p.driver.getEncoderY();
            int sx=p.initialParDirection==GoBildaPinpointDriver.EncoderDirection.REVERSED?-1:1;
            int sy=p.initialPerpDirection==GoBildaPinpointDriver.EncoderDirection.REVERSED?-1:1;
            long nx=0,ny=0; double h0=origin.heading.toDouble(),prevH=h0,yaw=0;
            log=new LabCsv("PoseCal","preset,event,t_s,signed_x_ticks,signed_y_ticks,yaw_deg,x_in,y_in,old_x_mm,old_y_mm,volts,status");file=log.file.getName();
            long t0=System.nanoTime();status="Running";boolean baseline=true;
            while(true){
                drive.updatePoseEstimate();Pose2d q=p.getPose();double h=q.heading.toDouble();
                yaw+=Math.IEEEremainder(h-prevH,2*Math.PI);prevH=h;
                int rx=p.driver.getEncoderX(),ry=p.driver.getEncoderY();nx+=(long)sx*(rx-lastX);ny+=(long)sy*(ry-lastY);lastX=rx;lastY=ry;
                double dx=q.position.x-origin.position.x,dy=q.position.y-origin.position.y;
                double x=dx*Math.cos(h0)+dy*Math.sin(h0),y=-dx*Math.sin(h0)+dy*Math.cos(h0),deg=Math.toDegrees(yaw),t=(System.nanoTime()-t0)*1e-9;
                if(!opModeIsActive()||gamepad1.back)status="Abort: STOP/BACK";
                else if(!gamepad1.right_bumper)status="Operator finished";
                else if(t>30)status="Abort: 30 sec limit";
                boolean finalRow=!status.equals("Running");
                log.row(LABEL[index],finalRow?"final":baseline?"baseline":"sample",t,nx,ny,deg,x,y,p.appliedXOffsetMm,p.appliedYOffsetMm,drive.voltageSensor.getVoltage(),status);baseline=false;
                if(finalRow){log.flush();advance=status.equals("Operator finished");break;}
                telemetry.addData("Target",LABEL[index]);telemetry.addData("Yaw / X / Y","%.2f / %.2f / %.2f",deg,x,y);
                telemetry.addData("Raw signed ticks",nx+" / "+ny);telemetry.addLine("Move slowly by hand; stop on physical marks, hold still 1 s, release RB.");telemetry.update();sleep(45);
            }
        }catch(Exception e){status="Abort: "+e.getMessage();advance=false;}
        finally{
            if(motors!=null)for(int i=0;i<4;i++){try{motors[i].setPower(0);if(old[i]!=null)motors[i].setZeroPowerBehavior(old[i]);}catch(RuntimeException ex){status+="; motor restore failed";}}
            if(log!=null)try{log.close();saved++;}catch(Exception e){status+="; CSV close failed";advance=false;}
        }
    }
}
