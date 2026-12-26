package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.advanced.ModelFlywheelSession;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Last unloaded integration test. Never moves unless A is freshly pressed during held RB. */
@TeleOp(name="V9.6 - Model Odometry Integration",group="Diagnostics")
public final class ModelOdometryIntegrationLab extends LinearOpMode {
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    @Override public void runOpMode(){
        waitForStart();boolean y=gamepad1.y,rb=gamepad1.right_bumper,armed=false,attempted=false;String result="Not run";
        while(opModeIsActive()){
            if(!gamepad1.right_bumper&&gamepad1.y&&!y&&!attempted)armed=true;
            if(gamepad1.back)armed=false;
            if(gamepad1.right_bumper&&!rb&&armed&&!attempted&&held()){
                armed=false;attempted=true;boolean moved=false,commanded=false,ready=false;double x=Double.NaN,yPos=Double.NaN;
                try{
                    FieldOdometry.initialize(this,FieldOdometry.pose(0,0,0));
                    try(ModelFlywheelSession session=new ModelFlywheelSession(this,17,60,this::held)){
                        boolean a=gamepad1.a;
                        while(held()&&session.running()){
                            boolean pressed=gamepad1.a;double t=session.elapsed();
                            if(!commanded&&pressed&&!a&&t>=2&&t<=5){
                                commanded=true;moved=ModelDriveBlocks.runFor(this,session,6,this::held);
                                if(!moved)break;
                                com.acmerobotics.roadrunner.Pose2d pose=FieldOdometry.sample(this);x=pose.position.x;yPos=pose.position.y;
                            }
                            if(commanded&&moved&&session.ready()){ready=true;break;}
                            telemetry.addData("Time / RPM","%.2f / %.0f",t,session.rpm());
                            telemetry.addLine("While holding RB, fresh A during 2-5 s commands ONE 6-inch forward move. Release RB/BACK aborts.");telemetry.addData("Drive complete",moved);telemetry.update();a=gamepad1.a;sleep(35);
                        }
                        result=commanded&&moved&&ready&&held()?"Passed functional integration":"Incomplete: "+session.status();
                    }
                }catch(Exception e){result="Abort: "+e.getMessage();}
                try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory");try(BufferedWriter w=new BufferedWriter(new FileWriter(File.createTempFile("FlywheelLab-ModelDrive96-",".csv",dir)))){w.write("commanded,move_complete,ready,x_in,y_in,status\n");w.write(String.format(Locale.US,"%b,%b,%b,%.4f,%.4f,%s%n",commanded,moved,ready,x,yPos,result.replace(',',';').replace('\n',' ')));}}catch(Exception e){result+="; log failed";}
            }
            y=gamepad1.y;rb=gamepad1.right_bumper;
            telemetry.addLine("ONLY after V9.2, V9.3 and V9.4 pass; verify forward path and pose setup.");telemetry.addLine("Unloaded, clear area. Y then RB, then A during 2-5 s.");telemetry.addData("Armed / attempted",armed+" / "+attempted);telemetry.addData("Result",result);telemetry.update();sleep(50);
        }
    }
}
