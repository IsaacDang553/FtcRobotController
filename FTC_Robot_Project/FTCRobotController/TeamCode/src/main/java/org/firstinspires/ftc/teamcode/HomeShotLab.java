package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.advanced.HomeShotRoutine;
import org.firstinspires.ftc.teamcode.advanced.HomeShotInput;
import java.io.*;
import java.util.Locale;

/** Manual three-ball experiment. No arming button, stage gate, or automatic repeat. */
@TeleOp(name="V10.3.7 - Three Ball RPM Fix",group="Diagnostics")
public final class HomeShotLab extends LinearOpMode {
    private int cap=1000,distance=0,attempts=0,successes=0;
    private boolean locked=false;
    private double lastPulse=Double.NaN;
    private String result="Check cap, ball path and backstop; preload while stopped; tap RB.";
    @Override public void runOpMode(){
        telemetry.addLine("Preload three balls while stopped. RB toggle, A feed, X exit, B no exit, BACK stop.");telemetry.update();waitForStart();
        boolean rb=gamepad1.right_bumper,u=gamepad1.dpad_up,d=gamepad1.dpad_down,l=gamepad1.dpad_left,r=gamepad1.dpad_right;
        while(opModeIsActive()){
            boolean RB=gamepad1.right_bumper,U=gamepad1.dpad_up,D=gamepad1.dpad_down,L=gamepad1.dpad_left,R=gamepad1.dpad_right;
            if(!locked&&!RB){if(U&&!u)cap=HomeShotInput.adjust(cap,gamepad1.left_bumper?250:50);if(D&&!d)cap=HomeShotInput.adjust(cap,gamepad1.left_bumper?-250:-50);if(L&&!l)distance=Math.max(0,distance-(gamepad1.left_bumper?12:1));if(R&&!r)distance=Math.min(300,distance+(gamepad1.left_bumper?12:1));}
            double v=battery();String blocker=locked?"Fault: STOP and export (see Last result)":gamepad1.back?"Release BACK":gamepad1.a?"Release A before starting":!Double.isFinite(v)||v>16?"Invalid battery reading":v<12.4?String.format(Locale.US,"Recharge: %.2f V (min 12.4)",v):"";
            if(RB&&!rb){
                attempts++;
                if(!saveStart(v,blocker)){locked=true;result="Start log failed: check storage";}
                else if(!blocker.isEmpty())result=blocker+"; release RB, correct, tap again";
                else{
                    telemetry.clearAll();telemetry.addLine("RB detected — checking hardware. Tap RB again or BACK to stop.");telemetry.update();
                    HomeShotRoutine.Result res=HomeShotRoutine.run(this,1,cap,60,true,distance);
                    result=res.status;if(Double.isFinite(res.lastPulseMs))lastPulse=res.lastPulseMs;
                    boolean benign=res.retryableSetup||res.ok||HomeShotInput.normalStop(res.status);
                    locked=!benign;
                    if(!saveObservation(res,res.exits,-1,false)){locked=true;result+="; observation save failed";}
                    successes+=res.exits;
                    result+=" | exits "+res.exits+"/3 | no exit marks "+res.misses;
                    // Require a new tap; never restart because RB remains down during observation.
                    rb=gamepad1.right_bumper;u=gamepad1.dpad_up;d=gamepad1.dpad_down;l=gamepad1.dpad_left;r=gamepad1.dpad_right;continue;
                }
            }
            telemetry.addData("STATE",locked?"FAULT — EXPORT":blocker.isEmpty()?"FLYWHEEL OFF":blocker);
            telemetry.addData("NEXT",locked?"STOP, export; inspect fault":blocker.isEmpty()?(RB?"Release RB, then tap to start":"Tap RB to start") : blocker);
            telemetry.addData("Feed maximum",cap+" ms (A release stops sooner)");
            telemetry.addData("Last actual feed",Double.isFinite(lastPulse)?String.format(Locale.US,"%.0f ms",lastPulse):"not measured");
            telemetry.addData("Battery / distance","%.2f V / %s",v,distance==0?"unknown":distance+" in");
            telemetry.addData("Sessions / observed exits",attempts+" / "+successes);
            telemetry.addData("Live inputs","RB=%b A=%b BACK=%b",RB,gamepad1.a,gamepad1.back);
            telemetry.addData("Last result",result);
            telemetry.addLine("UP/DOWN: cap +/-50 ms; LB: +/-250 ms. LEFT/RIGHT: distance.");
            telemetry.addLine("Preload while stopped. Verify cap; wait full stop and cooldown before touching. Intake OFF.");telemetry.update();
            rb=RB;u=U;d=D;l=L;r=R;sleep(20);
        }
    }
    private double battery(){try{return hardwareMap.voltageSensor.iterator().next().getVoltage();}catch(RuntimeException e){return Double.NaN;}}
    private boolean saveStart(double volts,String blocker){return saveCsv("FlywheelLab-Home1037-Start-","attempt,pulse_cap_ms,distance_in,battery_v,accepted,status",String.format(Locale.US,"%d,%d,%d,%.3f,%b,%s",attempts,cap,distance,volts,blocker.isEmpty(),clean(blocker.isEmpty()?"RB accepted":blocker)));}
    private boolean saveObservation(HomeShotRoutine.Result res,int exits,int hits,boolean issue){return saveCsv("FlywheelLab-Cal1037-Observation-","sample_file,stage,pulse_setting_ms,manual,distance_in,started,completed,controller_ok,last_command_ms,observed_exits,observed_hits,issue,operator_confirmed,status,no_exit_marks",String.format(Locale.US,"%s,1,%d,true,%d,%d,%d,%b,%.3f,%d,%d,%b,%b,%s,%d",res.sampleFile,cap,distance,res.started,res.completed,res.ok,res.lastPulseMs,exits,hits,issue,exits>0||res.misses>0||issue,clean(res.status),res.misses));}
    private boolean saveCsv(String prefix,String header,String line){try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())return false;File f=File.createTempFile(prefix,".csv",dir);try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){w.write(header+"\n"+line+"\n");}return true;}catch(IOException|RuntimeException e){telemetry.addData("Log error",String.valueOf(e.getMessage()));telemetry.update();return false;}}
    private static String clean(String s){return s.replace(',',';').replace('\n',' ');}
}
