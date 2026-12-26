package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Stationary calibration; revised lab-only PI; same hard electrical envelope. RB toggles; A is a level request. Three-ball stationary session. */
public final class HomeShotRoutine {
    private HomeShotRoutine(){}
    public static final double PARK_AT=24.5,MAX_SESSION=20.5;
    public static final class Result {
        public final int started,completed; public int exits,misses;public final String status;public final boolean ok,retryableSetup;public final String sampleFile;public final double lastPulseMs;
        Result(int started,int completed,String status,boolean ok,String sampleFile,double lastPulseMs){this(started,completed,status,ok,sampleFile,lastPulseMs,false);}
        Result(int started,int completed,String status,boolean ok,String sampleFile,double lastPulseMs,boolean retryableSetup){this.started=started;this.completed=completed;this.status=status;this.ok=ok;this.sampleFile=sampleFile;this.lastPulseMs=lastPulseMs;this.retryableSetup=retryableSetup;}
    }
    private static final class SetupRetry extends IllegalStateException {SetupRetry(String message){super(message);}}
    private static double now(){return System.nanoTime()*1e-9;}
    private static boolean same(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private static boolean stopped(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static boolean idle(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static final class Permission {
        final LinearOpMode op;final HomeShotInput toggle=new HomeShotInput(true);String reason="";
        Permission(LinearOpMode op){this.op=op;}
        boolean allowed(){if(!op.opModeIsActive()||op.isStopRequested()||Thread.currentThread().isInterrupted()){reason="STOP requested";return false;}
            if(op.gamepad1.back){reason="Operator BACK stop";return false;}
            if(!toggle.update(op.gamepad1.right_bumper)){reason="Operator RB off";return false;}return true;}
    }
    public static Result run(LinearOpMode op,int stage,double pulseMs,double tolerance,boolean manual,double distanceIn){
        int attempts=3;
        if(op==null)return new Result(0,0,"No OpMode",false,"",Double.NaN);
        Permission permission=new Permission(op);
        if(op!=null&&op.opModeIsActive()&&!op.isStopRequested()&&!permission.allowed())return new Result(0,0,"Setup: Operator stopped before start",false,"",Double.NaN,true);
        if(op==null||!permission.allowed()||stage<1||stage>2||!Double.isFinite(distanceIn)||distanceIn<0)return new Result(0,0,"Invalid or inactive trial",false,"",Double.NaN);
        double entered=now(),end=entered+MAX_SESSION;
        HomeShotSequence seq;
        try{seq=new HomeShotSequence(pulseMs,MAX_SESSION,tolerance,attempts,manual);}catch(IllegalArgumentException e){return new Result(0,0,e.getMessage(),false,"",Double.NaN);}
        DcMotorEx fly=null,transfer=null;DcMotor.RunMode oldMode=null;DcMotor.ZeroPowerBehavior oldZero=null;DcMotorSimple.Direction oldDirection=null;
        boolean owns=false,cleanup=true,normal=false,retryableSetup=false;BufferedWriter log=null;double raw=0,filtered=0,volts=0,amps=0,transferAmps=0,duty=0,feed=0;
        String sampleFile=""; double onBefore=Double.NaN,onAfter=Double.NaN,offBefore=Double.NaN,offAfter=Double.NaN,stagedIn=Double.NaN,sumA=Double.NaN; double finalT=Double.NaN,finalDt=Double.NaN,lastPulseMs=Double.NaN; int flyTicks=0,feedTicks=0;double feedVelocity=Double.NaN;
        BufferedWriter events=null;
        try{
            if(AdvancedSettings.WHEEL_TICKS_PER_REV!=28||!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<2350)throw new IllegalStateException("Verify 28-count encoder and speed limit");
            fly=op.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());transfer=op.hardwareMap.get(DcMotorEx.class,"transfer");
            if(same(fly,transfer))throw new IllegalStateException("Flywheel and transfer alias: check configuration");
            if(!stopped(fly)||!stopped(transfer))throw new SetupRetry("Flywheel/transfer not stopped. Wait for complete stop and cooldown.");
            DcMotorEx[] wheels=new DcMotorEx[4];String[] names={"frontRight","backRight","backLeft","frontLeft"};
            for(int i=0;i<4;i++){wheels[i]=op.hardwareMap.get(DcMotorEx.class,names[i]);if(same(wheels[i],fly)||same(wheels[i],transfer))throw new IllegalStateException("Drive/shooter motor alias");if(!idle(wheels[i]))throw new SetupRetry("Drivetrain not stopped: "+names[i]);for(int j=0;j<i;j++)if(same(wheels[i],wheels[j]))throw new IllegalStateException("Drive motor alias");}
            // Existing timed auto uses testmotor1 for intake. Never energize it here.
            DcMotorEx intake=op.hardwareMap.tryGet(DcMotorEx.class,"testmotor1");
            if(intake!=null&&(same(intake,fly)||same(intake,transfer)))throw new IllegalStateException("Intake/shooter motor alias");
            if(intake!=null&&!idle(intake))throw new SetupRetry("Intake not stopped");
            if(intake!=null)for(DcMotorEx w:wheels)if(same(intake,w))throw new IllegalStateException("Intake/drive alias");
            if(transfer.getMode()==DcMotor.RunMode.RUN_TO_POSITION||transfer.getMode()==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check transfer motor mode");
            VoltageSensor battery=op.hardwareMap.voltageSensor.iterator().next();volts=battery.getVoltage();if(!Double.isFinite(volts)||volts>16)throw new IllegalStateException("Invalid start voltage: "+volts);if(volts<12.4)throw new SetupRetry(String.format(Locale.US,"Battery %.2f V; recharge (start requires 12.4 V)",volts));
            String sensorName=AdvancedSettings.STAGED_BALL_SENSOR;DistanceSensor sensor=sensorName==null||sensorName.trim().isEmpty()?null:op.hardwareMap.get(DistanceSensor.class,sensorName.trim());
            double stagedDistance=AdvancedSettings.STAGED_BALL_DISTANCE;if(sensor!=null&&(!Double.isFinite(stagedDistance)||stagedDistance<=0))throw new IllegalStateException("Check staged ball sensor threshold");
            oldMode=fly.getMode();oldZero=fly.getZeroPowerBehavior();oldDirection=fly.getDirection();if(oldMode==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check flywheel mode");
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory unavailable");
            File f=File.createTempFile("FlywheelLab-Cal1037-",".csv",dir);sampleFile=f.getName();log=new BufferedWriter(new FileWriter(f));
            events=new BufferedWriter(new FileWriter(new File(dir,sampleFile.replace(".csv","-events.csv"))));events.write("pulse,event,call_begin_s,call_return_s,status\n");event(events,0,"CONFIG",0,now()-entered,"transfer mode="+transfer.getMode()+" direction="+transfer.getDirection()+" staged sensor="+(sensor==null?"none":sensorName)+" threshold_in="+stagedDistance+" controller=HomeLabVoltageController initial_v="+volts);events.flush();
            log.write("t_s,dt_s,stage,distance_in,target_rpm,rpm,filtered_rpm,volts,flywheel_a,transfer_a,sum_motor_a,flywheel_ticks,transfer_ticks,transfer_ticks_s,prior_flywheel_duty,prior_transfer_power,flywheel_duty,transfer_power,voltage_cap,staged_distance_in,staged,state,started,completed,in_band,ready,manual,pulse_ms,observed_exits,no_exit_marks,status\n");log.flush();
            if(!permission.allowed())throw new SetupRetry("Operator stopped before motor setup");
            owns=true;transfer.setPower(0);fly.setPower(0);fly.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            HomeLabVoltageController pi=new HomeLabVoltageController();double last=now(),highSince=Double.NaN,lastDisplay=0;boolean staged=true,oldA=op.gamepad1.a,oldX=op.gamepad1.x,oldB=op.gamepad1.b; DcMotor.RunMode transferMode=transfer.getMode();DcMotorSimple.Direction transferDirection=transfer.getDirection();
            while(permission.allowed()&&now()<end&&!seq.terminal()){
                // Shorten the next sampling interval near a feed deadline. No busy wait or second writer.
                double due=seq.secondsToFeedEnd(now()-entered);long wait=Double.isFinite(due)?Math.max(1,Math.min(45,(long)Math.ceil(due*1000))):45;
                op.sleep(wait);double t=now(),dt=t-last;last=t;
                if(dt<=0||dt>.25){seq.abort("Loop timing guard");break;}
                if(!permission.allowed()||t>=end){seq.abort(permission.reason.isEmpty()?"Session deadline reached":permission.reason);break;}
                raw=fly.getVelocity()*60/28;volts=battery.getVoltage();amps=fly.getCurrent(CurrentUnit.AMPS);transferAmps=transfer.getCurrent(CurrentUnit.AMPS);
                boolean safe=Double.isFinite(raw)&&raw>=-100&&raw<2350&&Double.isFinite(volts)&&volts>=11.5&&volts<=16&&Double.isFinite(amps)&&amps>=0&&amps<7.5&&Double.isFinite(transferAmps)&&transferAmps>=0;
                if(!Double.isFinite(fly.getPower())||!Double.isFinite(transfer.getPower())||Math.abs(fly.getPower()-duty)>.01||Math.abs(transfer.getPower()-feed)>.01||fly.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||fly.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION)safe=false;
                double motorCurrentSum=amps+transferAmps;double priorDuty=duty,priorFeed=feed;
                for(DcMotorEx wheel:wheels){double a=wheel.getCurrent(CurrentUnit.AMPS);if(!idle(wheel)||!Double.isFinite(a)||a<0||a>=3)safe=false;motorCurrentSum+=a;}
                if(intake!=null){double a=intake.getCurrent(CurrentUnit.AMPS);if(!idle(intake)||!Double.isFinite(a)||a<0)safe=false;motorCurrentSum+=a;}
                sumA=motorCurrentSum;
                if(transfer.getMode()!=transferMode||transfer.getDirection()!=transferDirection)safe=false;
                flyTicks=fly.getCurrentPosition();feedTicks=transfer.getCurrentPosition();feedVelocity=transfer.getVelocity();
                if(!Double.isFinite(feedVelocity))safe=false;
                if(!Double.isFinite(motorCurrentSum)||motorCurrentSum>=10)safe=false;
                if(amps>=6){if(Double.isNaN(highSince))highSince=t;else if(t-highSince>=.25)safe=false;}else highSince=Double.NaN;
                if(t-entered>2&&duty>.30&&raw<100)safe=false;
                if(sensor!=null){stagedIn=sensor.getDistance(DistanceUnit.INCH);staged=Double.isFinite(stagedIn)&&stagedIn>=0&&stagedIn<=stagedDistance;}
                filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-dt/.12));
                if(!safe){seq.abort(String.format(Locale.US,(Double.isFinite(raw)&&raw>=2350?"OVERSPEED: ":"Guard: ")+"RPM %.0f; battery %.2f V; fly %.2f A; transfer %.2f A; sum %.2f A. Check log/motor state",raw,volts,amps,transferAmps,sumA));break;}
                boolean x=op.gamepad1.x,b=op.gamepad1.b;
                if(x&&!oldX||b&&!oldB){
                    boolean conflict=x&&b;
                    boolean accepted=!conflict&&seq.observe(x);
                    event(events,seq.started(),conflict?"OBS_CONFLICT":accepted?(x?"OBS_EXIT":"OBS_NO_EXIT"):"OBS_IGNORED",t-entered,t-entered,"exits="+seq.exits()+" misses="+seq.misses());
                }
                oldX=x;oldB=b;
                boolean a=op.gamepad1.a;if(a!=oldA)event(events,seq.started(),a?"A_DOWN":"A_UP",t-entered,t-entered,seq.reason());double nextFeed=seq.step(t-entered,raw,filtered,safe,staged,a&&!oldA,a);oldA=a;
                if(seq.terminal()||!permission.allowed()||now()>=end||now()-t>.10){
                    normal=seq.state()==HomeShotSequence.State.COMPLETE&&permission.allowed()&&now()<end&&now()-t<=.10;
                    if(!seq.terminal())seq.abort(permission.reason.isEmpty()?"Deadline or stale I/O":permission.reason);
                    // A final successful sample is timestamped before cleanup, not after motor shutdown.
                    // Never delay a fault shutdown for file I/O.
                    if(normal){finalT=t-entered;finalDt=dt;}
                    break;
                }
                // Stop transfer first when a pulse ends; new power only after fresh readiness check.
                if(nextFeed==0&&feed!=0){offBefore=now()-entered;transfer.setPower(0);offAfter=now()-entered;feed=0;lastPulseMs=1000*(offAfter-onAfter);event(events,seq.started(),"OFF",offBefore,offAfter,seq.reason());}
                double nextDuty=pi.update(raw,filtered,volts,dt);
                if(!permission.allowed()||now()>=end||now()-t>.10){seq.abort(permission.reason.isEmpty()?"Deadline or stale I/O":permission.reason);break;}
                fly.setPower(nextDuty);duty=nextDuty;
                if(nextFeed!=feed){if(!permission.allowed()||now()>=end||now()-t>.10){seq.abort(permission.reason.isEmpty()?"Deadline or stale feed command":permission.reason);break;}if(!op.gamepad1.a){seq.abort("Operator A released before feed command");break;}onBefore=now()-entered;transfer.setPower(nextFeed);onAfter=now()-entered;feed=nextFeed;seq.acknowledgeOn(onAfter);event(events,seq.started(),"ON",onBefore,onAfter,seq.reason());}
                write(log,t-entered,dt,stage,distanceIn,raw,filtered,volts,amps,transferAmps,sumA,flyTicks,feedTicks,feedVelocity,priorDuty,priorFeed,duty,feed,seq,stagedIn,staged,manual,pulseMs);
                if(t-lastDisplay>=.20){op.telemetry.addData("Flywheel","ON | %.0f / 2250 RPM",filtered);op.telemetry.addData("State",seq.feeding()?"FEEDING":seq.state()==HomeShotSequence.State.RECOVER?"RECOVERING":seq.ready()?"READY":"SPINNING UP");op.telemetry.addData("Observed exits / no exit marks",seq.exits()+" / 3 | "+seq.misses());op.telemetry.addData("NEXT",seq.finishing()?"Final recovery, then automatic stop":seq.feeding()?"Release A when ball exits":seq.reason());op.telemetry.addData("Transfer",feed>0?String.format(Locale.US,"ON %.0f / %.0f ms",Math.max(0,1000*(now()-entered-onAfter)),pulseMs):"OFF");op.telemetry.addData("Battery / flywheel / transfer A","%.2f V / %.2f / %.2f",volts,amps,transferAmps);op.telemetry.addData("A / RB input","%b / %b",a,op.gamepad1.right_bumper);op.telemetry.addData("Time left","%.1f s",Math.max(0,end-now()));op.telemetry.addLine("X: ball exited (tap each ball); B: no exit. RB/BACK: stop.");op.telemetry.update();lastDisplay=t;}
            }
            if(!seq.terminal())seq.abort(permission.reason.isEmpty()?"Session deadline reached":permission.reason);
        }catch(SetupRetry e){retryableSetup=!owns;seq.abort("Setup: "+e.getMessage());}
        catch(Exception e){seq.abort("Abort: "+e.getClass().getSimpleName()+": "+e.getMessage());}
        finally{
            if(owns){
                try{offBefore=now()-entered;transfer.setPower(0);offAfter=now()-entered;if(feed!=0){lastPulseMs=1000*(offAfter-onAfter);if(events!=null)event(events,seq.started(),"OFF_CLEANUP",offBefore,offAfter,seq.reason());}}catch(Exception e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
                try{fly.setMode(oldMode);fly.setDirection(oldDirection);fly.setZeroPowerBehavior(oldZero);}catch(RuntimeException e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
            }
            if(events!=null)try{if(normal)event(events,seq.started(),"FINAL_READY",finalT,finalT,seq.reason());event(events,seq.started(),"END",now()-entered,now()-entered,seq.reason()+"; observed exits="+seq.exits()+"; no exit marks="+seq.misses());events.close();}catch(IOException e){cleanup=false;}
            if(log!=null){try{write(log,normal?finalT:now()-entered,normal?finalDt:Double.NaN,stage,distanceIn,raw,filtered,volts,amps,transferAmps,sumA,flyTicks,feedTicks,feedVelocity,duty,feed,0,0,seq,stagedIn,false,manual,pulseMs);log.flush();}catch(IOException e){cleanup=false;}finally{try{log.close();}catch(IOException e){cleanup=false;}}}
        }
        Result result=new Result(seq.started(),seq.completed(),seq.reason()+(cleanup?"":"; cleanup/log failure"),cleanup&&normal&&seq.state()==HomeShotSequence.State.COMPLETE,sampleFile,lastPulseMs,retryableSetup&&cleanup&&!owns);result.exits=seq.exits();result.misses=seq.misses();return result;
    }
    private static String clean(String s){return s.replace(',',';').replace('\n',' ');}
    private static void event(BufferedWriter w,int pulse,String event,double before,double after,String status)throws IOException{w.write(String.format(Locale.US,"%d,%s,%.6f,%.6f,%s%n",pulse,event,before,after,clean(status)));}
    private static void write(BufferedWriter w,double t,double dt,int stage,double distance,double raw,double filtered,double volts,double amps,double ta,double sum,int ticks,int feedTicks,double fv,double priorDuty,double priorFeed,double duty,double feed,HomeShotSequence s,double stagedIn,boolean staged,boolean manual,double ms)throws IOException{
        w.write(String.format(Locale.US,"%.6f,%.6f,%d,%.1f,2250,%.3f,%.3f,%.4f,%.4f,%.4f,%.4f,%d,%d,%.3f,%.6f,%.3f,%.6f,%.3f,%.5f,%.4f,%b,%s,%d,%d,%b,%b,%b,%.1f,%d,%d,%s%n",t,dt,stage,distance,raw,filtered,volts,amps,ta,sum,ticks,feedTicks,fv,priorDuty,priorFeed,duty,feed,HomeLabVoltageController.limit(volts),stagedIn,staged,s.state(),s.started(),s.completed(),s.inBand(),s.ready(),manual,ms,s.exits(),s.misses(),clean(s.reason())));
    }
}
