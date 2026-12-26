package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Follow-up validation; same controller and guards as V10.3. Hold RB throughout. */
public final class FollowupRoutine {
    private FollowupRoutine(){}
    public static final double PARK_AT=24.5,MAX_SESSION=20.5;
    public static final class Result {
        public final int started,completed;public final String status;public final boolean ok;public final String sampleFile;public final double lastPulseMs;
        Result(int started,int completed,String status,boolean ok,String sampleFile,double lastPulseMs){this.started=started;this.completed=completed;this.status=status;this.ok=ok;this.sampleFile=sampleFile;this.lastPulseMs=lastPulseMs;}
    }
    private static double now(){return System.nanoTime()*1e-9;}
    private static boolean same(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private static boolean stopped(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static boolean idle(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static boolean allowed(LinearOpMode op){return op.opModeIsActive()&&!op.isStopRequested()&&op.gamepad1.right_bumper&&!op.gamepad1.back&&!Thread.currentThread().isInterrupted();}
    public static Result run(LinearOpMode op,int stage,double pulseMs,double tolerance,double distanceIn,double elapsedAtEntry){
        int attempts=stage==3?3:stage==1?2:1; boolean manual=false;
        if(op==null||!allowed(op)||stage<1||stage>3||!Double.isFinite(elapsedAtEntry)||elapsedAtEntry<0||elapsedAtEntry>=PARK_AT||!Double.isFinite(distanceIn)||distanceIn<0)return new Result(0,0,"Invalid or inactive trial",false,"",Double.NaN);
        double entered=now(),end=entered+Math.min(MAX_SESSION,PARK_AT-elapsedAtEntry);
        FollowupSequence seq;
        try{seq=new FollowupSequence(stage,pulseMs,end-entered,tolerance);}catch(IllegalArgumentException e){return new Result(0,0,e.getMessage(),false,"",Double.NaN);}
        DcMotorEx fly=null,transfer=null;DcMotorEx[] wheels=new DcMotorEx[4];DcMotor.RunMode[] wheelModes=new DcMotor.RunMode[4];DcMotor.ZeroPowerBehavior[] wheelZeros=new DcMotor.ZeroPowerBehavior[4];DcMotorSimple.Direction[] wheelDirs=new DcMotorSimple.Direction[4];boolean ownsDrive=false;double drive=0,driveSeconds=0;DcMotor.RunMode oldMode=null;DcMotor.ZeroPowerBehavior oldZero=null;DcMotorSimple.Direction oldDirection=null;
        boolean owns=false,cleanup=true,normal=false;BufferedWriter log=null;double raw=0,filtered=0,volts=0,amps=0,transferAmps=0,duty=0,feed=0;
        boolean triggerLog=false,stationaryLog=false;String sampleFile=""; double onBefore=Double.NaN,onAfter=Double.NaN,offBefore=Double.NaN,offAfter=Double.NaN,stagedIn=Double.NaN,sumA=Double.NaN; double finalT=Double.NaN,finalDt=Double.NaN,lastPulseMs=Double.NaN; int flyTicks=0,feedTicks=0;double feedVelocity=Double.NaN;
        BufferedWriter events=null;
        try{
            if(AdvancedSettings.WHEEL_TICKS_PER_REV!=28||!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<2350)throw new IllegalStateException("Verify 28-count encoder and speed limit");
            fly=op.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());transfer=op.hardwareMap.get(DcMotorEx.class,"transfer");
            if(same(fly,transfer)||!stopped(fly)||!stopped(transfer))throw new IllegalStateException("Flywheel/transfer must be distinct and stopped");
            String[] names={"frontRight","backRight","backLeft","frontLeft"};
            for(int i=0;i<4;i++){wheels[i]=op.hardwareMap.get(DcMotorEx.class,names[i]);if(same(wheels[i],fly)||same(wheels[i],transfer)||!idle(wheels[i]))throw new IllegalStateException("Drivetrain must be stopped and separate");for(int j=0;j<i;j++)if(same(wheels[i],wheels[j]))throw new IllegalStateException("Drive motor alias");}
            // Existing timed auto uses testmotor1 for intake. Never energize it here.
            DcMotorEx intake=op.hardwareMap.tryGet(DcMotorEx.class,"testmotor1");
            if(intake!=null&&(same(intake,fly)||same(intake,transfer)||!idle(intake)))throw new IllegalStateException("Intake must be stopped and separate");
            if(intake!=null)for(DcMotorEx w:wheels)if(same(intake,w))throw new IllegalStateException("Intake/drive alias");
            if(stage==2){for(int i=0;i<4;i++){wheelModes[i]=wheels[i].getMode();wheelZeros[i]=wheels[i].getZeroPowerBehavior();wheelDirs[i]=wheels[i].getDirection();if(wheelModes[i]==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check wheel mode");}}
            if(transfer.getMode()==DcMotor.RunMode.RUN_TO_POSITION||transfer.getMode()==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check transfer motor mode");
            VoltageSensor battery=op.hardwareMap.voltageSensor.iterator().next();volts=battery.getVoltage();if(!Double.isFinite(volts)||volts<12.4||volts>16)throw new IllegalStateException("Recharge: start voltage must be 12.4–16 V");
            String sensorName=AdvancedSettings.STAGED_BALL_SENSOR;DistanceSensor sensor=sensorName==null||sensorName.trim().isEmpty()?null:op.hardwareMap.get(DistanceSensor.class,sensorName.trim());
            double stagedDistance=AdvancedSettings.STAGED_BALL_DISTANCE;if(sensor!=null&&(!Double.isFinite(stagedDistance)||stagedDistance<=0))throw new IllegalStateException("Check staged ball sensor threshold");
            oldMode=fly.getMode();oldZero=fly.getZeroPowerBehavior();oldDirection=fly.getDirection();if(oldMode==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check flywheel mode");
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory unavailable");
            File f=File.createTempFile("FlywheelLab-Follow104-",".csv",dir);sampleFile=f.getName();log=new BufferedWriter(new FileWriter(f));
            events=new BufferedWriter(new FileWriter(new File(dir,sampleFile.replace(".csv","-events.csv"))));events.write("pulse,event,call_begin_s,call_return_s,status\n");event(events,0,"CONFIG",0,now()-entered,"transfer mode="+transfer.getMode()+" direction="+transfer.getDirection()+" staged sensor="+(sensor==null?"none":sensorName)+" threshold_in="+stagedDistance+" initial_v="+volts+" match_elapsed_at_entry="+elapsedAtEntry+" stage="+stage+" tolerance_rpm="+tolerance);events.flush();
            log.write("t_s,dt_s,stage,nominal_start_distance_in,target_rpm,rpm,filtered_rpm,volts,flywheel_a,transfer_a,sum_motor_a,flywheel_ticks,transfer_ticks,transfer_ticks_s,prior_flywheel_duty,prior_transfer_power,flywheel_duty,transfer_power,voltage_cap,staged_distance_in,staged,state,started,completed,in_band,ready,manual,pulse_ms,status,driver_trigger,drive_duty,drive_seconds,match_elapsed_s,drive_stationary,tolerance_rpm\n");log.flush();
            owns=true;transfer.setPower(0);fly.setPower(0);fly.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            if(stage==2){ownsDrive=true;for(int i=0;i<4;i++){wheels[i].setPower(0);wheels[i].setDirection(i==3?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD);wheels[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);wheels[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);}}
            ReadyShotController pi=new ReadyShotController();double last=now(),highSince=Double.NaN,lastDisplay=0;boolean staged=true,trigger=false,stationary=true; DcMotor.RunMode transferMode=transfer.getMode();DcMotorSimple.Direction transferDirection=transfer.getDirection();
            while(allowed(op)&&now()<end&&!seq.terminal()){
                // Shorten the next sampling interval near a feed deadline. No busy wait or second writer.
                double due=seq.secondsToFeedEnd(now()-entered);long wait=Double.isFinite(due)?Math.max(1,Math.min(45,(long)Math.ceil(due*1000))):45;
                op.sleep(wait);double t=now(),dt=t-last;last=t;
                if(dt<=0||dt>.25){seq.abort("Loop timing guard");break;}
                if(!allowed(op)||t>=end){seq.abort("Stopped or parking deadline");break;}
                raw=fly.getVelocity()*60/28;volts=battery.getVoltage();amps=fly.getCurrent(CurrentUnit.AMPS);transferAmps=transfer.getCurrent(CurrentUnit.AMPS);
                boolean safe=Double.isFinite(raw)&&raw>=-100&&raw<2350&&Double.isFinite(volts)&&volts>=11.5&&volts<=16&&Double.isFinite(amps)&&amps>=0&&amps<7.5&&Double.isFinite(transferAmps)&&transferAmps>=0;
                if(Math.abs(fly.getPower()-duty)>.01||Math.abs(transfer.getPower()-feed)>.01||fly.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||fly.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION)safe=false;
                double motorCurrentSum=amps+transferAmps;double priorDuty=duty,priorFeed=feed;
                stationary=true;
                for(DcMotorEx wheel:wheels){double a=wheel.getCurrent(CurrentUnit.AMPS),power=wheel.getPower(),velocity=wheel.getVelocity();
                    if(!Double.isFinite(a)||a<0||a>=3||!Double.isFinite(power)||!Double.isFinite(velocity)||Math.abs(power-drive)>.01)safe=false;
                    if(Math.abs(power)>.001||Math.abs(velocity)>50)stationary=false;
                    if(stage!=2&&!idle(wheel))safe=false;motorCurrentSum+=a;}
                if(stage==2)for(int i=0;i<4;i++)if(wheels[i].getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||wheels[i].getDirection()!=(i==3?DcMotorSimple.Direction.REVERSE:DcMotorSimple.Direction.FORWARD))safe=false;
                if(stage==2&&drive>0)driveSeconds+=dt;
                if(intake!=null){double a=intake.getCurrent(CurrentUnit.AMPS);if(!idle(intake)||!Double.isFinite(a)||a<0)safe=false;motorCurrentSum+=a;}
                sumA=motorCurrentSum;
                if(transfer.getMode()!=transferMode||transfer.getDirection()!=transferDirection)safe=false;
                flyTicks=fly.getCurrentPosition();feedTicks=transfer.getCurrentPosition();feedVelocity=transfer.getVelocity();
                if(!Double.isFinite(motorCurrentSum)||motorCurrentSum>=10)safe=false;
                if(amps>=6){if(Double.isNaN(highSince))highSince=t;else if(t-highSince>=.25)safe=false;}else highSince=Double.NaN;
                if(t-entered>2&&duty>.30&&raw<100)safe=false;
                if(sensor!=null){stagedIn=sensor.getDistance(DistanceUnit.INCH);staged=Double.isFinite(stagedIn)&&stagedIn>=0&&stagedIn<=stagedDistance;}
                filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-dt/.12));
                if(!safe){seq.abort("Guard: inspect RPM/voltage/current/motor mode and command data");break;}
                trigger=op.gamepad1.right_trigger>=.5;triggerLog=trigger;stationaryLog=stationary;
                double nextDrive=FollowupSequence.driveCommand(stage,t-entered,op.gamepad1.left_stick_y,allowed(op));
                if(stage==2&&t-entered>=4&&driveSeconds<1){seq.abort("Missing at least one second of commanded drive");break;}
                boolean feedAllowed=stationary&&nextDrive==0&&(stage!=2||t-entered>=4&&driveSeconds>=1);
                double nextFeed=seq.step(t-entered,raw,filtered,safe,staged,trigger,feedAllowed);
                if(seq.terminal()||!allowed(op)||now()>=end||now()-t>.10){
                    normal=seq.state()==FollowupSequence.State.COMPLETE&&allowed(op)&&now()<end&&now()-t<=.10;
                    if(!seq.terminal())seq.abort("Stop/deadline/stale I/O");
                    // A final successful sample is timestamped before cleanup, not after motor shutdown.
                    // Never delay a fault shutdown for file I/O.
                    if(normal){finalT=t-entered;finalDt=dt;}
                    break;
                }
                // Stop transfer first when a pulse ends; new power only after fresh readiness check.
                if(nextFeed==0&&feed!=0){offBefore=now()-entered;transfer.setPower(0);offAfter=now()-entered;feed=0;lastPulseMs=1000*(offAfter-onAfter);event(events,seq.started(),"OFF",offBefore,offAfter,seq.reason());seq.acknowledgeOff(offAfter);}
                double nextDuty=pi.update(filtered,volts,dt);
                if(!allowed(op)||now()>=end||now()-t>.10){seq.abort("Stop/deadline/stale I/O");break;}
                fly.setPower(nextDuty);duty=nextDuty;
                if(ownsDrive){double cmd=FollowupSequence.driveCommand(stage,now()-entered,op.gamepad1.left_stick_y,allowed(op));if(!allowed(op)||now()>=end||now()-t>.10){seq.abort("Stale drive command");break;}if(cmd!=drive){for(DcMotorEx wheel:wheels)wheel.setPower(cmd);drive=cmd;}}
                if(nextFeed!=feed){if(!allowed(op)||now()>=end||now()-t>.10){seq.abort("Stop/deadline/stale feed command");break;}if(stage!=3&&op.gamepad1.right_trigger<.5){seq.abort("Trigger released before new pulse command");break;}if(drive!=0){seq.abort("Drive command active");break;}onBefore=now()-entered;transfer.setPower(nextFeed);onAfter=now()-entered;feed=nextFeed;seq.acknowledgeOn(onAfter);event(events,seq.started(),"ON",onBefore,onAfter,seq.reason());}
                write(log,t-entered,dt,stage,distanceIn,raw,filtered,volts,amps,transferAmps,sumA,flyTicks,feedTicks,feedVelocity,priorDuty,priorFeed,duty,feed,seq,stagedIn,staged,manual,pulseMs,triggerLog,drive,driveSeconds,elapsedAtEntry+t-entered,stationaryLog,tolerance);
                if(feed==0&&t-lastDisplay>=.2){op.telemetry.addData("RPM / target","%.0f / 2250",filtered);op.telemetry.addData("Transfer",seq.reason());op.telemetry.addData("Drive",stage==2?String.format(Locale.US,"%.1f s | %.2f | %.2f s commanded",t-entered,drive,driveSeconds):"Stationary");op.telemetry.addData("Feed pulses",seq.completed()+"/"+attempts);op.telemetry.addData("Session left (s)","%.1f",Math.max(0,end-now()));op.telemetry.update();lastDisplay=t;}
            }
            if(!seq.terminal())seq.abort("Stopped or parking deadline");
        }catch(Exception e){seq.abort("Abort: "+e.getClass().getSimpleName()+": "+e.getMessage());}
        finally{
            if(owns){
                try{offBefore=now()-entered;transfer.setPower(0);offAfter=now()-entered;}catch(Exception e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
                if(ownsDrive)for(DcMotorEx wheel:wheels)try{wheel.setPower(0);}catch(RuntimeException e){cleanup=false;}
                if(feed!=0&&events!=null)try{event(events,seq.started(),"OFF_CLEANUP",offBefore,offAfter,seq.reason());}catch(IOException e){cleanup=false;}
                try{fly.setMode(oldMode);fly.setDirection(oldDirection);fly.setZeroPowerBehavior(oldZero);}catch(RuntimeException e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
            }
            if(ownsDrive)for(int i=0;i<4;i++){try{wheels[i].setMode(wheelModes[i]);wheels[i].setDirection(wheelDirs[i]);wheels[i].setZeroPowerBehavior(wheelZeros[i]);}catch(RuntimeException e){cleanup=false;}try{wheels[i].setPower(0);}catch(RuntimeException e){cleanup=false;}}
            if(events!=null)try{if(normal)event(events,seq.started(),"FINAL_READY",finalT,finalT,seq.reason());double cleanupAt=now()-entered;event(events,seq.started(),"CLEANUP_RETURN",cleanupAt,cleanupAt,cleanup?"zero/restore calls returned":"cleanup failure");events.close();}catch(IOException e){cleanup=false;}
            if(log!=null){try{write(log,normal?finalT:now()-entered,normal?finalDt:Double.NaN,stage,distanceIn,raw,filtered,volts,amps,transferAmps,sumA,flyTicks,feedTicks,feedVelocity,duty,feed,0,0,seq,stagedIn,false,manual,pulseMs,triggerLog,drive,driveSeconds,elapsedAtEntry+(normal?finalT:now()-entered),stationaryLog,tolerance);log.flush();}catch(IOException e){cleanup=false;}finally{try{log.close();}catch(IOException e){cleanup=false;}}}
        }
        return new Result(seq.started(),seq.completed(),seq.reason()+(cleanup?"":"; cleanup/log failure"),cleanup&&normal&&seq.state()==FollowupSequence.State.COMPLETE,sampleFile,lastPulseMs);
    }
    private static String clean(String s){return s.replace(',',';').replace('\n',' ');}
    private static void event(BufferedWriter w,int pulse,String event,double before,double after,String status)throws IOException{w.write(String.format(Locale.US,"%d,%s,%.6f,%.6f,%s%n",pulse,event,before,after,clean(status)));}
    private static void write(BufferedWriter w,double t,double dt,int stage,double distance,double raw,double filtered,double volts,double amps,double ta,double sum,int ticks,int feedTicks,double fv,double priorDuty,double priorFeed,double duty,double feed,FollowupSequence s,double stagedIn,boolean staged,boolean manual,double ms,boolean trigger,double drive,double driveSeconds,double matchElapsed,boolean stationary,double tolerance)throws IOException{
        w.write(String.format(Locale.US,"%.6f,%.6f,%d,%.1f,2250,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d,%.3f,%.6f,%.3f,%.6f,%.3f,%.5f,%.4f,%b,%s,%d,%d,%b,%b,%b,%.1f,%s,%b,%.4f,%.4f,%.4f,%b,%.1f%n",t,dt,stage,distance,raw,filtered,volts,amps,ta,sum,ticks,feedTicks,fv,priorDuty,priorFeed,duty,feed,ReadyShotController.limit(volts),stagedIn,staged,s.state(),s.started(),s.completed(),s.inBand(),s.ready(),manual,ms,clean(s.reason()),trigger,drive,driveSeconds,matchElapsed,stationary,tolerance));
    }
}
