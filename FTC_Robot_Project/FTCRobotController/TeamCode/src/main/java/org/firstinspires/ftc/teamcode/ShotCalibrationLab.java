package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.advanced.ShotCalibrationRoutine;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** One guided calibration session; fresh RB starts each stage after preflight. */
@TeleOp(name="V10.3.4 - Simple Shot Lab",group="Experimental")
public final class ShotCalibrationLab extends LinearOpMode {
    static final int DEFAULT_METERED_CAP_MS=1000;
    static int measuredCandidate(double actualMs){if(!Double.isFinite(actualMs)||actualMs<45||actualMs>1005)return 0;int rounded=(int)Math.round(actualMs/10)*10;return rounded>=50&&rounded<=1000?rounded:0;}
    static String batteryBlocker(double v){if(!Double.isFinite(v)||v>16)return "Battery reading unavailable/invalid";if(v<12.4)return String.format(Locale.US,"Battery %.2f V: recharge to at least 12.4 V",v);return "";}
    static boolean advance(int stage,int exits,boolean issue,boolean saved,boolean ok,int complete){int expected=stage==3?3:1;return stage>=1&&stage<=3&&saved&&ok&&!issue&&complete==expected&&exits==expected;}
    static int adjust(int value,int step,int min,int max){return Math.max(min,Math.min(max,value+step));}
    static String startBlocker(int ms,boolean a,boolean back,boolean locked,int stage,double volts){
        if(locked)return "Safety lock: stop and export";
        if(stage>3)return "All stages complete";
        if(back)return "Release BACK";
        if(a)return "Release A before starting";
        if(ms<50||ms>1000)return stage==1?"Set approved metered cap (50–1000 ms)":"No valid measured pulse; export or enter verified timing";
        return batteryBlocker(volts);
    }
    static boolean freshRB(boolean current,boolean previous){return current&&!previous;}
    static boolean setupRetry(boolean eligible,int started,int completed){return eligible&&started==0&&completed==0;}
    @Override public void runOpMode(){
        telemetry.addLine("Press START. No Y arming step.");telemetry.update();
        waitForStart();int stage=1,ms=DEFAULT_METERED_CAP_MS,distance=0;boolean locked=false;
        boolean up=gamepad1.dpad_up,down=gamepad1.dpad_down,left=gamepad1.dpad_left,right=gamepad1.dpad_right,rb=gamepad1.right_bumper;
        int rbPresses=0;
        String status="Verify ball path, backstop and approved cap; hold RB to begin.";
        while(opModeIsActive()){
            boolean U=gamepad1.dpad_up,D=gamepad1.dpad_down,L=gamepad1.dpad_left,R=gamepad1.dpad_right,RB=gamepad1.right_bumper;
            boolean A=gamepad1.a,BACK=gamepad1.back;
            double voltage=readBattery();
            if(!locked&&stage<=3&&!RB){
                if(stage!=3&&U&&!up)ms=ms==0?50:adjust(ms,gamepad1.left_bumper?100:10,50,1000);
                if(stage!=3&&D&&!down)ms=ms<=50?0:adjust(ms,gamepad1.left_bumper?-100:-10,50,1000);
                if(stage==1&&L&&!left)distance=adjust(distance,gamepad1.left_bumper?-12:-1,0,300);
                if(stage==1&&R&&!right)distance=adjust(distance,gamepad1.left_bumper?12:1,0,300);
            }
            String blocker=startBlocker(ms,A,BACK,locked,stage,voltage);
            if(freshRB(RB,rb)){
                rbPresses++;
                logInput(stage,ms,voltage,blocker.isEmpty(),blocker.isEmpty()?"RB accepted; checking hardware":blocker);
                if(!blocker.isEmpty())status="Not started: "+blocker+". Release RB and retry after correction.";
                else{
                    telemetry.clearAll();telemetry.addLine("RB detected: checking battery, motors and configuration...");telemetry.addLine("Keep RB held. Release RB or BACK to stop.");telemetry.update();
                    ShotCalibrationRoutine.Result res=ShotCalibrationRoutine.run(this,stage,ms,60,stage==1,distance);
                    if(setupRetry(res.retryableSetup,res.started,res.completed)){
                        Observation setup=new Observation();setup.wasManual=stage==1;
                        if(save(res,stage,ms,distance,setup.wasManual,setup))status=res.status+". Correct issue, release RB, then hold RB again.";
                        else{locked=true;status="Setup log failed; export and inspect storage.";}
                    }else{
                        Observation observation=observe(res,stage);observation.wasManual=stage==1;
                        boolean saved=save(res,stage,ms,distance,stage==1,observation);
                        if(advance(stage,observation.exits,observation.issue,saved&&observation.confirmed,res.ok,res.completed)){
                            stage++;
                            status=stage==4?"All stages recorded; export":"Pass. Wait for full stop/cooldown, load next ball(s), then hold RB.";
                            if(stage==2){ms=measuredCandidate(res.lastPulseMs);status=ms>0?"Measured "+ms+" ms automatically filled. Review, reload, then hold RB.":"Measured timing outside range. Export for review.";}
                        }else{locked=true;status="Incomplete/fault/unknown observation: export. "+res.status;}
                    }
                    // Require RB release after every return; no restart from a held button.
                    up=gamepad1.dpad_up;down=gamepad1.dpad_down;left=gamepad1.dpad_left;right=gamepad1.dpad_right;rb=true;
                    continue;
                }
            }
            telemetry.addData("Stage",stage==1?"1/3: ONE ball timing":stage==2?"2/3: ONE ball confirmation":stage==3?"3/3: THREE staged balls":"Finished");
            telemetry.addData("State",locked?"HARD LOCK - export":stage>3?"COMPLETE":!blocker.isEmpty()?"CHECK SETUP":RB?"RELEASE RB TO RETRY":"READY TO START - hold RB");
            telemetry.addData("NEXT",locked?"Stop and export fault":stage>3?"Stop and export all data":!blocker.isEmpty()?blocker:RB?"Release RB; then hold it again":"Hold RB to spin up; then "+(stage==1?"hold A when READY":"tap A when READY"));
            telemetry.addData(stage==1?"Approved metered cap (not shot time)":"Measured pulse candidate",ms+" ms");
            telemetry.addData("Battery (V)","%.2f",voltage);
            telemetry.addData("Distance",distance==0?"not entered":distance+" in");
            telemetry.addData("RB presses detected",rbPresses);
            telemetry.addData("Inputs","RB=%b A=%b Y=%b BACK=%b",RB,A,gamepad1.y,BACK);
            telemetry.addData("Last result",status);
            telemetry.addLine("RB starts directly. Y saves observations only. Release RB/BACK aborts.");
            telemetry.addLine("Wait for complete stop/cooldown before reloading. D-pad adjusts cap/distance; LB coarse.");telemetry.update();
            up=U;down=D;left=L;right=R;rb=RB;sleep(20);
        }
    }
    private double readBattery(){try{return hardwareMap.voltageSensor.iterator().next().getVoltage();}catch(RuntimeException e){return Double.NaN;}}
    private void logInput(int stage,int ms,double volts,boolean accepted,String why){
        try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())return;
            File f=File.createTempFile("FlywheelLab-UX1034-Start-",".csv",dir);
            try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){w.write("stage,pulse_setting_ms,battery_v,rb_accepted,status\n");w.write(String.format(Locale.US,"%d,%d,%.3f,%b,%s%n",stage,ms,volts,accepted,why.replace(',',';').replace('\n',' ')));}
        }catch(IOException|RuntimeException e){telemetry.addData("Start log error",String.valueOf(e.getMessage()));}
    }
    private static final class Observation {int exits=-1,hits=-1;boolean issue=false,confirmed=false,wasManual=false;}
    private Observation observe(ShotCalibrationRoutine.Result res,int stage){
        Observation o=new Observation();int n=stage==3?3:1;boolean u=gamepad1.dpad_up,d=gamepad1.dpad_down,l=gamepad1.dpad_left,r=gamepad1.dpad_right,y=gamepad1.y,x=gamepad1.x,a=gamepad1.a;
        while(opModeIsActive()){
            boolean U=gamepad1.dpad_up,D=gamepad1.dpad_down,L=gamepad1.dpad_left,R=gamepad1.dpad_right,Y=gamepad1.y,X=gamepad1.x;
            boolean A=gamepad1.a;
            if(!gamepad1.right_bumper){
                if(A&&!a)o.exits=n; // Explicit operator assertion, never inferred from motor pulses.
                if(U&&!u)o.exits=adjust(o.exits,1,-1,n);
                if(D&&!d)o.exits=adjust(o.exits,-1,-1,n);
                if(R&&!r)o.hits=adjust(o.hits,1,-1,n);
                if(L&&!l)o.hits=adjust(o.hits,-1,-1,n);
                if(X&&!x)o.issue=!o.issue;
                if(Y&&!y&&o.exits>=0&&(o.hits<0||o.exits>=o.hits)){o.confirmed=true;break;}
            }
            if(gamepad1.back){o.issue=true;break;}
            telemetry.addData("Controller result",res.status);telemetry.addData("Pulses completed",res.completed);telemetry.addData("Last measured command duration (ms)","%.1f",res.lastPulseMs);
            telemetry.addData("Observed balls exited",o.exits<0?"unknown":o.exits);telemetry.addData("Observed hits",o.hits<0?"unknown":o.hits);telemetry.addData("Jam / abnormal behavior",o.issue);
            telemetry.addLine("Release RB. A: confirm ALL expected balls exited (only if observed). UP/DOWN: other count; LEFT/RIGHT: hits; X: issue; Y saves. BACK saves partial and locks.");telemetry.addLine("Do not touch or reload until ALL moving parts fully stop.");telemetry.update();
            u=U;d=D;l=L;r=R;y=Y;x=X;a=A;sleep(20);
        }
        return o;
    }
    private boolean save(ShotCalibrationRoutine.Result res,int stage,int ms,int distance,boolean manual,Observation o){
        try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory");File f=File.createTempFile("FlywheelLab-Cal103-Observation-",".csv",dir);
            try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){w.write("sample_file,stage,pulse_setting_ms,manual,distance_in,started,completed,controller_ok,last_command_ms,observed_exits,observed_hits,issue,operator_confirmed,status\n");w.write(String.format(Locale.US,"%s,%d,%d,%b,%d,%d,%d,%b,%.3f,%d,%d,%b,%b,%s%n",res.sampleFile,stage,ms,manual,distance,res.started,res.completed,res.ok,res.lastPulseMs,o.exits,o.hits,o.issue,o.confirmed,res.status.replace(',',';').replace('\n',' ')));}return true;
        }catch(IOException e){telemetry.addData("Observation log error",e.getMessage());telemetry.update();return false;}
    }
}
