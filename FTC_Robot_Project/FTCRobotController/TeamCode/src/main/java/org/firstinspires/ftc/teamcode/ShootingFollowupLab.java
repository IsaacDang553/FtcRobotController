package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.advanced.FollowupRoutine;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Follow-up tests. Enter confirmed V10.3 pulse, do not guess. */
@TeleOp(name="V10.4 - Shooting Follow-up",group="Experimental")
public final class ShootingFollowupLab extends LinearOpMode {
    static boolean advance(int stage,int exits,boolean issue,boolean saved,boolean ok,int complete){int expected=stage==3?3:stage==1?2:1;return stage>=1&&stage<=3&&saved&&ok&&!issue&&complete==expected&&exits==expected;}
    static int adjust(int value,int step,int min,int max){return Math.max(min,Math.min(max,value+step));}
    @Override public void runOpMode(){
        waitForStart();int stage=1,ms=0,distance=0;boolean armed=false,locked=false;int elapsed=0,tolerance=60;
        boolean up=gamepad1.dpad_up,down=gamepad1.dpad_down,left=gamepad1.dpad_left,right=gamepad1.dpad_right,x=gamepad1.x,y=gamepad1.y,rb=gamepad1.right_bumper;
        String status="Enter ONLY the confirmed V10.3 fixed pulse; Y confirms calibration.";
        while(opModeIsActive()){
            boolean U=gamepad1.dpad_up,D=gamepad1.dpad_down,L=gamepad1.dpad_left,R=gamepad1.dpad_right,X=gamepad1.x,Y=gamepad1.y,RB=gamepad1.right_bumper;
            if(gamepad1.back){armed=false;locked=true;status="Stopped; export available data";}
            if(!locked&&stage<=3&&!RB){
                if(stage==1&&U&&!up){ms=ms==0?50:adjust(ms,gamepad1.left_bumper?100:10,50,1000);armed=false;}
                if(stage==1&&D&&!down){ms=ms<=50?0:adjust(ms,gamepad1.left_bumper?-100:-10,50,1000);armed=false;}
                if(stage==1&&L&&!left){distance=adjust(distance,gamepad1.left_bumper?-12:-1,0,300);armed=false;}
                if(stage==1&&R&&!right){distance=adjust(distance,gamepad1.left_bumper?12:1,0,300);armed=false;}
                if(stage==1&&X&&!x){tolerance=tolerance==30?60:tolerance-10;armed=false;}
                if(stage==3&&L&&!left){elapsed=adjust(elapsed,-1,0,20);armed=false;}
                if(stage==3&&R&&!right){elapsed=adjust(elapsed,1,0,20);armed=false;}
                if(Y&&!y&&ms>=50&&gamepad1.right_trigger<.1&&Math.abs(gamepad1.left_stick_y)<.1&&!gamepad1.back){armed=true;status="Armed: hold RB from stationary";}
            }
            if(!locked&&stage<=3&&armed&&RB&&!rb&&gamepad1.right_trigger<.1&&Math.abs(gamepad1.left_stick_y)<.1&&!gamepad1.back){
                armed=false;
                FollowupRoutine.Result res=FollowupRoutine.run(this,stage,ms,tolerance,distance,stage==3?elapsed:0);
                // Even an aborted run is recorded, including preflight errors when no sample file exists.
                Observation observation=observe(res,stage);
                boolean saved=save(res,stage,ms,tolerance,distance,stage==3?elapsed:0,observation);
                if(advance(stage,observation.exits,observation.issue,saved,res.ok,res.completed)){
                    stage++;status=stage==4?"All stages recorded; export":"Pass. Wait for full stop/cooldown, stage balls, then Y.";
                }else{locked=true;status="Incomplete/fault/unknown observation: export; do not bypass. "+res.status;}
            }
            telemetry.addData("Stage",stage==1?"1: TWO balls, driver trigger":stage==2?"2: ONE ball, drive then shoot":stage==3?"3: THREE balls, autonomous timing": "Finished");
            telemetry.addData("Pulse setting",ms+" ms (confirmed V10.3 setting)");
            telemetry.addData("Nominal starting target distance",distance==0?"not entered":distance+" in");
            telemetry.addData("Tolerance",tolerance+" RPM");telemetry.addData("Armed / locked",armed+" / "+locked);telemetry.addLine(status);
            telemetry.addData("Auto elapsed at entry",elapsed+" s (stage 3 only)");telemetry.addLine("Stage 1: UP/DOWN pulse, LEFT/RIGHT distance; LB coarse; X tolerance. Stage 3: LEFT/RIGHT elapsed offset.");
            telemetry.addLine("Y arm, hold RB; stages 1/2 use right trigger; stage 3 automatic. Release RB/BACK abort.");telemetry.update();
            up=gamepad1.dpad_up;down=gamepad1.dpad_down;left=gamepad1.dpad_left;right=gamepad1.dpad_right;x=gamepad1.x;y=gamepad1.y;rb=gamepad1.right_bumper;sleep(45);
        }
    }
    private static final class Observation {int exits=-1,hits=-1;boolean issue=false,confirmed=false;}
    private Observation observe(FollowupRoutine.Result res,int stage){
        Observation o=new Observation();int n=stage==3?3:stage==1?2:1;boolean u=gamepad1.dpad_up,d=gamepad1.dpad_down,l=gamepad1.dpad_left,r=gamepad1.dpad_right,y=gamepad1.y,x=gamepad1.x;
        while(opModeIsActive()){
            if(!gamepad1.right_bumper){
                if(gamepad1.dpad_up&&!u)o.exits=adjust(o.exits,1,-1,n);
                if(gamepad1.dpad_down&&!d)o.exits=adjust(o.exits,-1,-1,n);
                if(gamepad1.dpad_right&&!r)o.hits=adjust(o.hits,1,-1,n);
                if(gamepad1.dpad_left&&!l)o.hits=adjust(o.hits,-1,-1,n);
                if(gamepad1.x&&!x)o.issue=!o.issue;
                if(gamepad1.y&&!y&&(o.hits<0||o.exits>=o.hits)){o.confirmed=true;break;}
            }
            if(gamepad1.back){o.issue=true;break;}
            telemetry.addData("Controller result",res.status);telemetry.addData("Pulses completed",res.completed);telemetry.addData("Last measured command duration (ms)","%.1f",res.lastPulseMs);
            telemetry.addData("Observed balls exited",o.exits<0?"unknown":o.exits);telemetry.addData("Observed hits",o.hits<0?"unknown":o.hits);telemetry.addData("Jam / abnormal behavior",o.issue);
            telemetry.addLine("Release RB. UP/DOWN: exits; RIGHT/LEFT: hits; X: issue; Y save. Unknown stays unknown.");telemetry.addLine("Do not touch or reload until ALL moving parts fully stop.");telemetry.update();
            u=gamepad1.dpad_up;d=gamepad1.dpad_down;l=gamepad1.dpad_left;r=gamepad1.dpad_right;y=gamepad1.y;x=gamepad1.x;sleep(45);
        }
        return o;
    }
    private boolean save(FollowupRoutine.Result res,int stage,int ms,int tolerance,int distance,int elapsed,Observation o){
        try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory");File f=File.createTempFile("FlywheelLab-Follow104-Observation-",".csv",dir);
            try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){w.write("sample_file,stage,pulse_setting_ms,tolerance_rpm,elapsed_at_entry_s,nominal_start_distance_in,started,completed,controller_ok,last_command_ms,observed_exits,observed_hits,issue,operator_confirmed,status\n");w.write(String.format(Locale.US,"%s,%d,%d,%d,%d,%d,%d,%d,%b,%.3f,%d,%d,%b,%b,%s%n",res.sampleFile,stage,ms,tolerance,elapsed,distance,res.started,res.completed,res.ok,res.lastPulseMs,o.exits,o.hits,o.issue,o.confirmed,res.status.replace(',',';').replace('\n',' ')));}return o.confirmed;
        }catch(IOException e){telemetry.addData("Observation log error",e.getMessage());telemetry.update();return false;}
    }
}
