package org.firstinspires.ftc.teamcode;

import android.content.SharedPreferences;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.advanced.HomeShotRoutine;
import org.firstinspires.ftc.teamcode.advanced.HomeShotInput;
import org.firstinspires.ftc.teamcode.advanced.HomeWatch;
import java.io.*;
import java.util.Locale;

@TeleOp(name="V10.3.9 - Three Ball Timing",group="Diagnostics")
public final class HomeShotLab extends LinearOpMode {
    private static final String KEY="approvedCapMs";
    private int cap,distance,attempts,approved;
    private boolean locked;
    private String result="Check ball path and backstop. Preload only when stopped and cool.";
    private double stopped=Double.NaN;
    private HomeShotRoutine.Result pending;
    private int exits,misses,usedCap,usedDistance;
    private double cooldown;
    private static double now(){return System.nanoTime()*1e-9;}

    @Override public void runOpMode(){
        SharedPreferences prefs=hardwareMap.appContext.getSharedPreferences("HomeShotLab",0);
        approved=cap=HomeWatch.storedCap(prefs.getInt(KEY,1000));
        telemetry.addLine("RB approves displayed cap and confirms cooldown. BACK stops.");
        telemetry.addData("Feed maximum",cap+" ms");telemetry.update();waitForStart();
        boolean rb=gamepad1.right_bumper,u=gamepad1.dpad_up,d=gamepad1.dpad_down;
        boolean l=gamepad1.dpad_left,r=gamepad1.dpad_right,x=gamepad1.x,b=gamepad1.b;
        double lastDisplay=-1,restSince=Double.NaN,v=Double.NaN;
        boolean ready=false;
        try{
            while(opModeIsActive()){
                boolean RB=gamepad1.right_bumper,U=gamepad1.dpad_up,D=gamepad1.dpad_down;
                boolean L=gamepad1.dpad_left,R=gamepad1.dpad_right,X=gamepad1.x,B=gamepad1.b;
                if(!locked&&!RB){
                    int increment=gamepad1.left_bumper?250:50;
                    if(U&&!u)cap=HomeShotInput.adjust(cap,increment);
                    if(D&&!d)cap=HomeShotInput.adjust(cap,-increment);
                    if(L&&!l)distance=Math.max(0,distance-(gamepad1.left_bumper?12:1));
                    if(R&&!r)distance=Math.min(300,distance+(gamepad1.left_bumper?12:1));
                }
                if(pending!=null&&pending.acknowledged>0&&!gamepad1.back&&!RB&&X!=B&&exits<3&&(X&&!x||B&&!b)){
                    if(X)exits++;else misses++;
                    if(!save("Home1039-Mark-","sample_ref,epoch_ms,observed_exits,no_exit_marks,event,association,pulse,acknowledged",
                            pending.sampleFile+","+System.currentTimeMillis()+","+exits+","+misses+","+(X?"OBS_EXIT":"OBS_NO_EXIT")+
                            ",SESSION_ONLY,,"+pending.acknowledged)){
                        locked=true;result+=" | Mark log failed";
                    }
                }
                if(now()-lastDisplay>=.25||RB&&!rb||U&&!u||D&&!d){
                    v=battery();
                    if(!locked){
                        try{
                            if(!HomeShotRoutine.atRest(this))restSince=Double.NaN;
                            else if(Double.isNaN(restSince))restSince=now();
                        }catch(RuntimeException e){locked=true;result="Standstill check failed: "+e.getMessage();}
                    }
                    boolean measured=now()-restSince>=.5;
                    String blocker=locked?"FAULT LOCKED | STOP and inspect":gamepad1.back?"Release BACK":
                        gamepad1.a||X||B?"Release A/X/B":!measured?"Waiting for standstill":
                        !Double.isFinite(v)||v>16?"Invalid voltage":v<12.4?"Recharge (12.4 V minimum)":"";
                    boolean canStart=blocker.isEmpty();
                    if(RB&&!rb&&ready&&canStart){
                        attempts++;
                        if(!finishObservation()||(approved!=cap&&!prefs.edit().putInt(KEY,cap).commit())
                            ||!save("Home1039-Start-",
                            "attempt,pulse_cap_ms,distance_in,battery_v,accepted,status,epoch_ms,cooldown_s,cooldown_confirmed",
                            attempts+","+cap+","+distance+","+v+",true,RB approved,"+System.currentTimeMillis()+","+(now()-stopped)+",true")){
                            locked=true;result+=" | Storage failure. STOP.";
                        }else{
                            approved=usedCap=cap;usedDistance=distance;cooldown=now()-stopped;
                            pending=HomeShotRoutine.run(this,1,cap,60,true,distance);
                            result=pending.status;locked=pending.end.fault();
                            exits=pending.exits;misses=pending.misses;
                            if(Double.isFinite(pending.stoppedAt))stopped=pending.stoppedAt;
                        }
                        ready=false;restSince=Double.NaN;lastDisplay=-1;
                        rb=gamepad1.right_bumper;x=gamepad1.x;b=gamepad1.b;
                        u=gamepad1.dpad_up;d=gamepad1.dpad_down;l=gamepad1.dpad_left;r=gamepad1.dpad_right;
                        continue;
                    }
                    ready=canStart&&!RB;
                    telemetry.addData("OFF",canStart?"When cool, tap RB to approve cap + start":blocker);
                    telemetry.addData("Cooldown",Double.isFinite(stopped)?String.format(Locale.US,"%.1f s off | temperature unknown",now()-stopped):"Verify manually | temperature unknown");
                    telemetry.addData("A feed maximum",cap+" ms"+(approved!=cap?" (pending)":"")+" | release stops");
                    telemetry.addData("Battery / distance","%.2f V / %s",v,distance==0?"unknown":distance+" in");
                    telemetry.addData("Last stop",result);
                    if(pending!=null&&pending.acknowledged>0){
                        telemetry.addData("Last feed","%.0f ms",pending.lastPulseMs);
                        telemetry.addData("X exit / B no exit",exits+" / "+misses+" | "+HomeWatch.outcome(exits,misses));
                    }
                    telemetry.addLine("UP/DOWN ±50 ms (LB ±250). LEFT/RIGHT distance. BACK stop.");
                    telemetry.update();lastDisplay=now();
                }
                rb=RB;u=U;d=D;l=L;r=R;x=X;b=B;sleep(20);
            }
        }finally{
            if(!finishObservation()){telemetry.addLine("Observation write failed");telemetry.update();}
        }
    }

    // One final observation per session, linked by original sample name, including late marks.
    private boolean finishObservation(){
        if(pending==null)return true;
        HomeShotRoutine.Result s=pending;
        boolean marked=exits+misses>0;
        boolean ok=save("Cal1039-Observation-",
            "sample_file,stage,pulse_setting_ms,manual,distance_in,started,completed,controller_ok,last_command_ms,observed_exits,observed_hits,issue,operator_confirmed,status,no_exit_marks,outcome,shutdown,powered_s,cooldown_s,battery_v,flywheel_a,transfer_a,acknowledged,epoch_ms",
            s.sampleFile+",1,"+usedCap+",true,"+usedDistance+","+s.started+","+s.completed+","+!s.end.fault()+","+s.lastPulseMs+","+
            (marked?exits:-1)+",-1,"+s.end.fault()+","+marked+","+s.status.replace(',',';').replace('\n',' ')+","+misses+","+
            HomeWatch.outcome(exits,misses)+","+s.end+","+s.powered+","+cooldown+","+s.volts+","+s.flyA+","+s.transferA+","+
            s.acknowledged+","+System.currentTimeMillis());
        if(ok)pending=null;
        return ok;
    }
    private double battery(){
        try{return hardwareMap.voltageSensor.iterator().next().getVoltage();}
        catch(RuntimeException e){return Double.NaN;}
    }
    private boolean save(String prefix,String header,String line){
        try{
            File dir=AppUtil.ROBOT_DATA_DIR;
            if(!dir.isDirectory()&&!dir.mkdirs())return false;
            File f=File.createTempFile("FlywheelLab-"+prefix,".csv",dir);
            try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){
                w.write(header+",controller_version\n"+line+","+HomeWatch.VERSION+"\n");
            }
            return true;
        }catch(IOException|RuntimeException e){return false;}
    }
}
