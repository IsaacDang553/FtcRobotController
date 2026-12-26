package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.acmerobotics.roadrunner.Pose2d;
import org.firstinspires.ftc.teamcode.advanced.ModelFlywheelSession;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Time-limited unloaded integration. Run V9.2 first. Each move requires a new explicit A press. */
@TeleOp(name="V9.7.1 - Rapid Integration",group="Diagnostics")
public final class RapidIntegrationLab extends LinearOpMode {
    static double duration(int preset){return preset==0?20.5:17;}
    static boolean window(int preset,double t){return Double.isFinite(t)&&(preset==0?t>=12&&t<14:preset==1&&t>=2&&t<5);}
    static boolean authorize(int preset,double t,boolean held,boolean freshA,boolean commanded,boolean baselineReady){
        return held&&freshA&&!commanded&&window(preset,t)&&(preset==1||baselineReady);
    }
    static boolean pass(boolean moved,boolean observed,boolean saved,String terminal){
        return moved&&observed&&saved&&"Duration reached".equals(terminal);
    }
    static double[] relativePose(Pose2d start,Pose2d end){
        double h=start.heading.toDouble(),dx=end.position.x-start.position.x,dy=end.position.y-start.position.y;
        return new double[]{Math.cos(h)*dx+Math.sin(h)*dy,-Math.sin(h)*dx+Math.cos(h)*dy,
            Math.toDegrees(Math.IEEEremainder(end.heading.toDouble()-h,2*Math.PI))};
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private int completed=0; private boolean locked=false, startedAny=false;
    private String result="Ready";
    @Override public void runOpMode(){
        waitForStart();boolean y=gamepad1.y,rb=gamepad1.right_bumper,b=gamepad1.b,armed=false;
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r&&!armed&&!startedAny&&gamepad1.b&&!b&&!gamepad1.back){completed=1;result="Spin-up only selected; earlier ready-drive must already have passed";}
            if(!r&&gamepad1.y&&!y&&!locked&&completed<2&&!gamepad1.back)armed=true;
            if(gamepad1.back)armed=false;
            if(r&&!rb&&armed&&!locked&&completed<2&&held()){armed=false;startedAny=true;runTrial(completed);}
            y=gamepad1.y;rb=gamepad1.right_bumper;b=gamepad1.b;
            telemetry.addLine("ONLY after both V9.2 trials pass, forward odometry verified, clear unloaded robot.");
            telemetry.addData("Sequence position",completed+"/2 (B skips previously passed ready-drive before arming)");
            telemetry.addData("Next",completed==2?"Export":completed==0?"Stationary then READY drive (A at 12-14 s)":"Spin-up drive (A at 2-5 s)");
            telemetry.addData("Armed / locked",armed+" / "+locked);telemetry.addData("Result",result);
            telemetry.addLine("Y, hold RB; fresh A only in window. Wait for full stop/cooldown. Release/BACK aborts.");telemetry.update();sleep(50);
        }
    }
    private void runTrial(int preset){
        boolean commanded=false,moved=false,observed=false,baselineReady=false,saved=false;
        double begin=Double.NaN,end=Double.NaN,x=Double.NaN,y=Double.NaN,heading=Double.NaN,firstReady=Double.NaN,afterReady=Double.NaN;
        String source="",terminal="Not started";
        try{
            if(!held())throw new IllegalStateException("Permission released");
            if(!FieldOdometry.isInitialized(this))FieldOdometry.initialize(this,FieldOdometry.pose(0,0,0));
            FieldOdometry.sample(this); // require valid tracking; never reset an existing field pose
            try(ModelFlywheelSession session=new ModelFlywheelSession(this,duration(preset),60,this::held)){
                source=session.csvName();boolean a=gamepad1.a;double readySince=Double.NaN,postSince=Double.NaN;
                while(held()&&session.running()){
                    double t=session.elapsed();boolean ready=session.ready(),pressed=gamepad1.a;
                    if(!commanded){
                        if(ready){if(Double.isNaN(readySince))readySince=t;baselineReady=t-readySince>=.5;}else{readySince=Double.NaN;baselineReady=false;}
                        if(authorize(preset,t,held(),pressed&&!a,commanded,baselineReady)){
                            commanded=true;begin=t;
                            Pose2d start=FieldOdometry.sample(this);
                            moved=ModelDriveBlocks.runFor(this,session,6,this::held);end=session.elapsed();
                            if(!moved){terminal="Move failed: "+session.status();break;}
                            Pose2d pose=FieldOdometry.sample(this);
                            double[] relative=relativePose(start,pose);x=relative[0];y=relative[1];heading=relative[2];
                            readySince=Double.NaN;postSince=Double.NaN;
                        }else if(t>=(preset==0?14:5)){terminal="Missed command window or baseline not ready";break;}
                    }else if(moved){
                        if(ready){if(Double.isNaN(postSince))postSince=t;if(t-postSince>=.5){observed=true;if(Double.isNaN(afterReady))afterReady=t;}}else postSince=Double.NaN;
                    }
                    a=pressed;
                    telemetry.addData("Preset",preset==0?"Ready-state drive":"Spin-up drive");
                    telemetry.addData("Elapsed / RPM","%.2f / %.0f",t,session.rpm());
                    telemetry.addData("Ready / command window",ready+" / "+(window(preset,t)&&!commanded&&(preset==1||baselineReady)?"PRESS A":"WAIT"));
                    telemetry.addData("Move / observed post-readiness",moved+" / "+observed);telemetry.update();sleep(35);
                }
                firstReady=session.firstReady();
                if(!session.running()&&terminal.equals("Not started"))terminal=session.status();
                else if(terminal.equals("Not started"))terminal="Interrupted: "+session.status();
                // Never count a requested stop or early release as normal completion.
            }
        }catch(Exception e){terminal="Abort: "+e.getMessage();}
        boolean candidate=pass(moved,observed,true,terminal)&&held();
        try{
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory");
            try(BufferedWriter w=new BufferedWriter(new FileWriter(File.createTempFile("FlywheelLab-Rapid971-",".csv",dir)))){
                w.write("preset,session_csv,commanded,move_complete,baseline_ready_before_command,post_ready_observed,move_start_s,move_end_s,first_ready_s,post_ready_s,relative_x_in,relative_y_in,relative_heading_deg,passed,status\n");
                w.write(String.format(Locale.US,"%s,%s,%b,%b,%b,%b,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%.4f,%b,%s%n",preset==0?"ready_drive":"spinup_drive",source,commanded,moved,baselineReady,observed,begin,end,firstReady,afterReady,x,y,heading,candidate,terminal.replace(',',';').replace('\n',' ')));
            }saved=true;
        }catch(Exception e){terminal+="; result log failed";}
        if(candidate&&saved){completed++;result="Passed; wait for full stop and cooldown";}
        else{locked=true;result=terminal+"; export partial data";}
        if(!candidate||!saved)FieldOdometry.invalidate(this);
    }
}
