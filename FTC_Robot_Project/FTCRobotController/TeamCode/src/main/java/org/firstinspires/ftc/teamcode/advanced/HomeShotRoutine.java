package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;
import org.firstinspires.ftc.teamcode.advanced.HomeWatch.End;

/** Stationary calibration; revised lab-only PI; same hard electrical envelope. RB toggles; A is a level request. Three-ball stationary session. */
public final class HomeShotRoutine {
    private HomeShotRoutine(){}
    public static final double MAX_SESSION=HomeWatch.SESSION;
    public static final class Result {
        public final int started,completed,acknowledged,exits,misses;
        public final String status,sampleFile;
        public final End end;
        public double powered,stoppedAt=Double.NaN,volts,flyA,transferA;
        public final double lastPulseMs;
        Result(HomeShotSequence seq,int on,String file,double pulse,End end,String why){
            started=seq.started();completed=seq.completed();acknowledged=on;
            exits=seq.exits();misses=seq.misses();sampleFile=file;lastPulseMs=pulse;
            this.end=end;status=(end.fault()?"Fault ":"")+end+" "+why;
        }
    }

    // No filesystem calls while powered. Record the final partial cycle too.
    private static final class Trace {
        final StringBuilder samples=new StringBuilder(192000), events=new StringBuilder(16000);
        final double[] auxCalls=new double[15];
        double bulk,flyCurrent,transferCurrent,flyPosition,transferPosition,transferSpeed,offChecks;
        private static String columns(){
            StringBuilder out=new StringBuilder(",bulk_ms,fly_current_ms,transfer_current_ms,fly_position_ms,transfer_position_ms,transfer_speed_ms,off_checks_ms");
            for(String motor:new String[]{"frontRight","backRight","backLeft","frontLeft","intake"})
                for(String item:new String[]{"current","power","velocity"})
                    out.append(',').append(motor).append('_').append(item).append("_ms");
            return out.toString();
        }
        final StringBuilder timing=new StringBuilder("controller_version,t_s,dt_s,sleep_ms,speed_ms,battery_ms,current_ms,motor_checks_ms,aux_ms,encoder_ms,range_ms,fly_write_ms,transfer_write_ms,log_ms,telemetry_ms,cycle_ms,phase,age_ms,status"+columns()+"\n");
        double start,dt,sleep,speed,battery,current,motors,aux,encoder,range,fly,transfer,log,display,age;
        String phase="setup";
        boolean open;
        void begin(double t,double interval,double slept){
            java.util.Arrays.fill(auxCalls,Double.NaN);
            bulk=flyCurrent=transferCurrent=flyPosition=transferPosition=transferSpeed=Double.NaN;
            offChecks=0;
            open=true;start=t;dt=interval;sleep=slept;
            speed=battery=current=motors=aux=encoder=range=fly=transfer=log=display=age=Double.NaN;
        }
        void finish(double origin,String reason){
            if(!open)return;
            double total=now()-start;
            timing.append(HomeWatch.VERSION).append(',').append(start-origin).append(',').append(dt);
            for(double v:new double[]{sleep,speed,battery,current,motors,aux,encoder,range,fly,transfer,log,display,total})
                timing.append(',').append(v*1000);
            timing.append(',').append(phase).append(',').append(age*1000).append(',').append(clean(reason));
            for(double v:new double[]{bulk,flyCurrent,transferCurrent,flyPosition,transferPosition,transferSpeed,offChecks})
                timing.append(',').append(v*1000);
            for(double v:auxCalls)timing.append(',').append(v*1000);
            timing.append('\n');
            open=false;
        }
    }
    /** The OpMode thread alone owns transfer writes, including mid-read deadline checks. */
    private static final class Feed {
        final Trace trace;
        final LinearOpMode op;
        final DcMotorEx motor;
        final double origin,cap;
        int pulse,marks;
        boolean active,released;
        double on,off=Double.NaN,duration=Double.NaN;
        boolean recoveryPending;
        Feed(Trace tr,LinearOpMode op,DcMotorEx motor,double origin,double ms){
            this.trace=tr;this.op=op;this.motor=motor;this.origin=origin;cap=ms/1000;
        }
        void start(double begin,double returned,int pulse){
            on=returned;off=Double.NaN;active=true;released=false;this.pulse=pulse;marks=0;
            event(trace.events,pulse,"ON",begin,returned,"command_cap_ms="+cap*1000);
        }
        void poll(){
            if(!active)return;
            double mark=now();
            boolean held=op.gamepad1.a;
            if(!held||mark-origin-on>=cap-HomeCycle.OFF_LEAD){
                released=!held;
                stop(released?"A released":"Cap stop requested");
            }
            trace.offChecks+=now()-mark;
        }
        void stop(String why){
            double before=now()-origin;
            motor.setPower(0);
            off=now()-origin;active=false;recoveryPending=true;
            trace.transfer=off-before;
            duration=1000*(off-on);
            event(trace.events,pulse,"OFF",before,off,why,"COMMAND",0,duration,duration-cap*1000,Double.NaN);
        }
        void observe(boolean accepted,boolean exit,HomeShotSequence seq){
            double at=now()-origin;
            if(accepted)marks++;
            event(trace.events,pulse,accepted?(exit?"OBS_EXIT":"OBS_NO_EXIT"):"OBS_IGNORED",at,at,
                "exits="+seq.exits()+" misses="+seq.misses(),accepted?"LATEST_ON":"UNASSIGNED",
                accepted?marks:0,Double.NaN,Double.NaN,Double.NaN);
        }
        void recovery(double sample,boolean qualified){
            if(!recoveryPending||!qualified||sample<off)return;
            event(trace.events,pulse,"READY_AGAIN",sample,now()-origin,"First qualified sample",
                "AFTER_OFF",0,Double.NaN,Double.NaN,sample-off);
            recoveryPending=false;
        }
    }
    private static final class SetupRetry extends IllegalStateException {SetupRetry(String message){super(message);}}
    private static double now(){return System.nanoTime()*1e-9;}
    private static boolean same(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private static boolean idle(DcMotorEx m){
        double power=m.getPower(),velocity=m.getVelocity();
        return Double.isFinite(power)&&Math.abs(power)<=.001&&Double.isFinite(velocity)&&Math.abs(velocity)<=50;
    }
    private static boolean stationary(DcMotorEx m){
        return m.getPower()==0&&m.getVelocity()==0;
    }
    public static boolean atRest(LinearOpMode op){
        try(HomeCycle check=new HomeCycle(op.hardwareMap)){
            check.open();
            check.snapshot();
            return stationary(op.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim()))
                && stationary(op.hardwareMap.get(DcMotorEx.class,"transfer"));
        }
    }
    private static final class Permission {
        final LinearOpMode op;final HomeShotInput toggle=new HomeShotInput(true);String reason="";
        Permission(LinearOpMode op){this.op=op;}
        // SDK 12 opModeIsActive() also calls idle(). Check the same flags without yielding inside reads.
        boolean allowed(){if(op.isStopRequested()||!op.isStarted()||Thread.currentThread().isInterrupted()){reason="STOP requested";return false;}
            if(op.gamepad1.back){reason="Operator BACK stop";return false;}
            if(!toggle.update(op.gamepad1.right_bumper)){reason="Operator RB off";return false;}return true;}
    }
    public static Result run(LinearOpMode op,int stage,double pulseMs,double tolerance,boolean manual,double distanceIn){
        HomeShotSequence seq=new HomeShotSequence(pulseMs,MAX_SESSION,tolerance,3,manual);
        Permission permission=new Permission(op);
        if(!permission.allowed())return new Result(seq,0,"",Double.NaN,End.OPERATOR,permission.reason);
        if(stage<1||stage>2||!Double.isFinite(distanceIn)||distanceIn<0)
            return new Result(seq,0,"",Double.NaN,End.CONFIG_FAULT,"Invalid trial");
        Trace tr=new Trace();
        double entered=now(),end=entered+MAX_SESSION;
        End cause=End.CONFIG_FAULT;
        String why="Setup incomplete";
        int acknowledged=0;
        double powerStart=Double.NaN,powerStop=Double.NaN;
        HomeCycle cycle=null;
        Feed pulse=null;
        File sample=null;
        StringBuilder log=tr.samples,events=tr.events;
        DcMotorEx fly=null,transfer=null;DcMotor.RunMode oldMode=null;DcMotor.ZeroPowerBehavior oldZero=null;DcMotorSimple.Direction oldDirection=null;
        boolean owns=false,cleanup=true;
        double raw=Double.NaN,filtered=0,volts=Double.NaN,amps=Double.NaN,transferAmps=Double.NaN,duty=0,feed=0;
        String sampleFile=""; double onBefore=Double.NaN,onAfter=Double.NaN,offBefore=Double.NaN,offAfter=Double.NaN,stagedIn=Double.NaN,sumA=Double.NaN; double lastPulseMs=Double.NaN; int flyTicks=0,feedTicks=0;double feedVelocity=Double.NaN;

        try{
            if(AdvancedSettings.WHEEL_TICKS_PER_REV!=28||!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<2350)throw new IllegalStateException("Verify 28-count encoder and speed limit");
            fly=op.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());transfer=op.hardwareMap.get(DcMotorEx.class,"transfer");
            if(same(fly,transfer))throw new IllegalStateException("Flywheel and transfer alias: check configuration");
            cycle=new HomeCycle(op.hardwareMap);
            cycle.open();
            cycle.snapshot();
            pulse=new Feed(tr,op,transfer,entered,pulseMs);
            if(!stationary(fly)||!stationary(transfer))throw new SetupRetry("Flywheel/transfer not stopped. Wait for complete stop and cooldown.");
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
            sample=File.createTempFile("FlywheelLab-Cal1039-",".csv",dir);
            sampleFile=sample.getName();
            events.append("pulse,event,call_begin_s,call_return_s,status,controller_version,association,mark_index,duration_ms,cap_error_ms,recovery_s\n");
            event(events,0,"CONFIG",0,now()-entered,"cap_ms="+pulseMs+" controller=HomeLabVoltageController initial_v="+volts
                +" bulk_modules="+cycle.count()+" period_ms=65 off_lead_ms=9 transfer mode="+transfer.getMode()+" direction="+transfer.getDirection()+" staged sensor="+sensorName+" threshold_in="+stagedDistance);
            log.append("t_s,dt_s,stage,distance_in,target_rpm,rpm,filtered_rpm,volts,flywheel_a,transfer_a,sum_motor_a,flywheel_ticks,transfer_ticks,transfer_ticks_s,prior_flywheel_duty,prior_transfer_power,flywheel_duty,transfer_power,voltage_cap,staged_distance_in,staged,state,started,completed,in_band,ready,manual,pulse_ms,observed_exits,no_exit_marks,status,controller_version,remaining_s,pulse\n");
            if(!permission.allowed())throw new SetupRetry(permission.reason);
            if(op.gamepad1.a)throw new SetupRetry("Release A before start");
            owns=true;transfer.setPower(0);fly.setPower(0);fly.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            HomeLabVoltageController pi=new HomeLabVoltageController();double last=now(),highSince=Double.NaN,lastDisplay=0;boolean staged=true,oldA=op.gamepad1.a,oldX=op.gamepad1.x,oldB=op.gamepad1.b; DcMotor.RunMode transferMode=transfer.getMode();DcMotorSimple.Direction transferDirection=transfer.getDirection();
            while(true){
                double beforeSleep=now();
                long wait=HomeCycle.sleepMs(beforeSleep-last,end-beforeSleep,seq.secondsToFeedEnd(beforeSleep-entered));
                if(!permission.allowed()){cause=End.OPERATOR;why=permission.reason;break;}
                if(beforeSleep>=end){cause=End.TIME_LIMIT;why="Session expired";break;}
                if(wait>0&&(feed==0||op.gamepad1.a))op.sleep(wait);
                double t=now(),dt=t-last;last=t;
                tr.begin(t,dt,t-beforeSleep);
                tr.phase="wake";
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}

                double priorDuty=duty,priorFeed=feed;
                pulse.poll();
                if(!pulse.active)feed=0;
                tr.phase="bulk";
                double bulkBegin=now();
                cycle.snapshot();
                tr.bulk=now()-bulkBegin;
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                pulse.poll();
                tr.phase="speed";
                double mark=now();raw=fly.getVelocity()*60/28;tr.speed=now()-mark;
                if(!Double.isFinite(raw)||raw< -100||raw>=2350){
                    cause=End.MOTOR_FAULT;why=(raw>=2350?"OVERSPEED ":"Invalid encoder RPM ")+raw;break;
                }
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                tr.phase="battery";
                mark=now();volts=battery.getVoltage();tr.battery=now()-mark;
                pulse.poll();
                tr.phase="current";
                mark=now();amps=fly.getCurrent(CurrentUnit.AMPS);tr.flyCurrent=now()-mark;
                pulse.poll();
                double second=now();transferAmps=transfer.getCurrent(CurrentUnit.AMPS);tr.transferCurrent=now()-second;
                tr.current=now()-mark;
                pulse.poll();
                if(!pulse.active)feed=0;
                if(amps>=6){if(Double.isNaN(highSince))highSince=t;}else highSince=Double.NaN;
                sumA=amps+transferAmps;
                String electrical=HomeWatch.electrical(volts,amps,transferAmps,sumA,t-highSince);
                if(electrical!=null){cause=End.ELECTRICAL_FAULT;why=electrical;break;}
                if(t-entered>2&&duty>.30&&raw<100){cause=End.MOTOR_FAULT;why="No speed RPM "+raw;break;}
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                tr.phase="motor_state";
                mark=now();
                double fp=fly.getPower(),tp=transfer.getPower();
                if(!Double.isFinite(fp)||!Double.isFinite(tp)||Math.abs(fp-duty)>.01||Math.abs(tp-feed)>.01
                        ||fly.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||fly.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION
                        ||transfer.getMode()!=transferMode||transfer.getDirection()!=transferDirection){
                    cause=End.MOTOR_FAULT;why="Power/mode/direction conflict fly="+fp+" transfer="+tp;break;
                }
                tr.motors=now()-mark;
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                mark=now();
                for(int i=0;i<=wheels.length;i++){
                    DcMotorEx motor=i<wheels.length?wheels[i]:intake;
                    if(motor==null)continue;
                    tr.phase=i<wheels.length?names[i]:"intake";
                    pulse.poll();
                    double call=now();
                    double current=motor.getCurrent(CurrentUnit.AMPS);
                    tr.auxCalls[i*3]=now()-call;
                    if(!Double.isFinite(current)||current<0||(i<wheels.length&&current>=3)){
                        cause=End.ELECTRICAL_FAULT;why=tr.phase+" current A "+current;break;
                    }
                    sumA+=current;
                    if(sumA>=10){cause=End.ELECTRICAL_FAULT;why="Current subtotal reached 10 A at "+tr.phase+": "+sumA;break;}
                    call=now();double power=motor.getPower();tr.auxCalls[i*3+1]=now()-call;
                    call=now();double velocity=motor.getVelocity();tr.auxCalls[i*3+2]=now()-call;
                    if(!Double.isFinite(power)||Math.abs(power)>.001||!Double.isFinite(velocity)||Math.abs(velocity)>50){
                        cause=End.MOTOR_FAULT;why=tr.phase+" not idle power="+power+" ticks_s="+velocity;break;
                    }
                    cause=check(tr,permission,entered);
                    if(cause!=null){why=detail(cause,tr,permission);break;}
                }
                tr.aux=now()-mark;
                if(cause!=null)break;
                electrical=HomeWatch.electrical(volts,amps,transferAmps,sumA,t-highSince);
                if(electrical!=null){cause=End.ELECTRICAL_FAULT;why=electrical;break;}
                tr.phase="encoder";
                pulse.poll();
                mark=now();flyTicks=fly.getCurrentPosition();tr.flyPosition=now()-mark;
                second=now();feedTicks=transfer.getCurrentPosition();tr.transferPosition=now()-second;
                second=now();feedVelocity=transfer.getVelocity();tr.transferSpeed=now()-second;
                tr.encoder=now()-mark;
                if(!Double.isFinite(feedVelocity)){cause=End.MOTOR_FAULT;why="Invalid transfer velocity";break;}
                if(sensor!=null){
                    tr.phase="range";mark=now();stagedIn=sensor.getDistance(DistanceUnit.INCH);
                    tr.range=now()-mark;staged=Double.isFinite(stagedIn)&&stagedIn>=0&&stagedIn<=stagedDistance;
                }
                pulse.poll();
                tr.phase="after_reads";
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-dt/.12));
                boolean x=op.gamepad1.x,b=op.gamepad1.b;
                if(x&&!oldX||b&&!oldB){
                    boolean accepted=x!=b&&seq.observe(x);
                    pulse.observe(accepted,x,seq);
                }
                oldX=x;oldB=b;
                boolean a=!(seq.feeding()&&pulse.released)&&op.gamepad1.a;
                if(a!=oldA)event(events,acknowledged,a?"A_DOWN":"A_UP",now()-entered,now()-entered,seq.reason());
                double nextFeed=seq.step(t-entered,raw,filtered,true,staged,a&&!oldA,a);
                oldA=a;
                pulse.recovery(t-entered,seq.qualifiedThisSample());
                if(seq.terminal()){
                    why=seq.reason();
                    cause=seq.state()==HomeShotSequence.State.COMPLETE?End.COMPLETE:
                        why.equals("Insufficient time for another pulse")?End.TIME_LIMIT:End.MOTOR_FAULT;
                    break;
                }
                pulse.poll();
                if(pulse.active&&nextFeed==0)pulse.stop(seq.reason());
                // An OFF during sensor reads can precede the scheduler's sampled deadline.
                if(!pulse.active&&seq.feeding()&&acknowledged==seq.started()){
                    seq.finishFeed(!pulse.released);
                    nextFeed=feed=0;
                }
                if(!pulse.active)feed=0;
                double nextDuty=pi.update(raw,filtered,volts,dt);
                tr.phase="before_fly_write";
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                mark=now();
                if(!Double.isFinite(powerStart)&&nextDuty>0)powerStart=mark;
                fly.setPower(nextDuty);tr.fly=now()-mark;duty=nextDuty;
                tr.phase="after_fly_write";
                cause=check(tr,permission,entered);
                if(cause!=null){why=detail(cause,tr,permission);break;}
                if(pulse.active){
                    pulse.poll();
                    if(!pulse.active){
                        seq.finishFeed(!pulse.released);
                        feed=nextFeed=0;
                    }
                }
                if(nextFeed!=feed){
                    if(!op.gamepad1.a){cause=End.OPERATOR;why="A released before transfer";break;}
                    tr.phase="transfer_on";
                    onBefore=now()-entered;transfer.setPower(nextFeed);onAfter=now()-entered;
                    tr.transfer=onAfter-onBefore;feed=nextFeed;acknowledged++;
                    pulse.start(onBefore,onAfter,acknowledged);
                    cause=check(tr,permission,entered);
                    if(cause!=null){why=detail(cause,tr,permission);break;}
                    seq.acknowledgeOn(onAfter);
                }
                tr.phase="sample";
                mark=now();
                row(log,t-entered,dt,stage,distanceIn,2250,raw,filtered,volts,amps,transferAmps,sumA,flyTicks,feedTicks,
                    feedVelocity,priorDuty,priorFeed,duty,feed,HomeLabVoltageController.limit(volts),stagedIn,staged,
                    seq.state(),seq.started(),seq.completed(),seq.inBand(),seq.ready(),manual,pulseMs,seq.exits(),seq.misses(),
                    clean(seq.reason()),HomeWatch.VERSION,Math.max(0,end-t),acknowledged);
                tr.log=now()-mark;
                if(t-lastDisplay>=.25&&seq.secondsToFeedEnd(now()-entered)>.020){
                    tr.phase="display";mark=now();
                    op.telemetry.addData("RPM / remaining","%.0f / 2250 | %.1f s",filtered,Math.max(0,end-now()));
                    op.telemetry.addData("Transfer", (feed>0?"ON":"OFF")+" | max "+(int)pulseMs+" ms");
                    op.telemetry.addData("NEXT",seq.reason());
                    op.telemetry.addData("X exit / B miss",seq.exits()+" / "+seq.misses());
                    op.telemetry.addData("V / fly A / feed A","%.2f / %.2f / %.2f",volts,amps,transferAmps);
                    op.telemetry.addLine("Hold A to feed. Release stops. RB or BACK off.");
                    op.telemetry.update();tr.display=now()-mark;lastDisplay=t;
                }
                // A blocked telemetry call must not disappear behind a simultaneous deadline.
                if(now()-t>HomeWatch.LOOP){
                    cause=End.TIMING_FAULT;
                    tr.age=now()-t;
                    why="Loop watchdog 250 ms at "+tr.phase+" cycle_ms="+tr.age*1000;
                    break;
                }
                tr.phase="cycle_end";
                tr.finish(entered,"OK");
            }
        }catch(SetupRetry e){cause=permission.reason.isEmpty()?End.SETUP_WAIT:End.OPERATOR;why=e.getMessage();}
        catch(Exception e){cause=owns||e instanceof IOException?End.IO_FAULT:End.CONFIG_FAULT;
            why=tr.phase+" "+e.getClass().getSimpleName()+" "+e.getMessage();}
        finally{
            double shutdown=now();
            if(owns){
                try{offBefore=now()-entered;transfer.setPower(0);offAfter=now()-entered;}
                catch(RuntimeException e){cleanup=false;offAfter=Double.NaN;}
                try{fly.setPower(0);powerStop=now();}catch(RuntimeException e){cleanup=false;}
                try{fly.setMode(oldMode);fly.setDirection(oldDirection);fly.setZeroPowerBehavior(oldZero);}
                catch(RuntimeException e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
            }
            if(cycle!=null)try{cycle.close();}catch(RuntimeException e){cleanup=false;why+="; bulk restore failed";}
            if(pulse!=null){
                lastPulseMs=pulse.duration;
                if(pulse.recoveryPending||pulse.active)
                    event(events,acknowledged,"RECOVERY_CENSORED",shutdown-entered,shutdown-entered,"No later readiness before shutdown");
            }
            if(pulse!=null&&pulse.active){
                lastPulseMs=1000*(offAfter-onAfter);
                event(events,acknowledged,"OFF_CLEANUP",offBefore,offAfter,why,
                    "COMMAND",0,lastPulseMs,lastPulseMs-pulseMs,Double.NaN);
            }
            if(!cleanup){why=cause+" "+why+"; motor cleanup failed";cause=End.CLEANUP_FAULT;}
            if(sample!=null){
                tr.finish(entered,cause+" "+why);
                double powered=Double.isNaN(powerStart)?0:powerStop-powerStart;
                String status=(cause.fault()?"Fault ":"")+cause+" "+why;
                row(log,shutdown-entered,Double.NaN,stage,distanceIn,2250,raw,filtered,volts,amps,transferAmps,sumA,
                    flyTicks,feedTicks,feedVelocity,duty,feed,cleanup?0:Double.NaN,cleanup?0:Double.NaN,
                    HomeLabVoltageController.limit(volts),stagedIn,false,cause,seq.started(),seq.completed(),false,false,
                    manual,pulseMs,seq.exits(),seq.misses(),clean(status),HomeWatch.VERSION,Math.max(0,end-shutdown),acknowledged);
                event(events,acknowledged,"END",shutdown-entered,now()-entered,status+" powered_s="+powered);
                try{
                    double flushStart=now();
                    flush(sample,log);
                    flush(side(sample,"timing"),tr.timing);
                    event(events,acknowledged,"DATA_FLUSH",flushStart-entered,now()-entered,"sample and timing disk write");
                    flush(side(sample,"events"),events);
                }catch(IOException|RuntimeException e){why=status+"; log failure "+e;cause=End.IO_FAULT;}
            }
        }
        Result result=new Result(seq,acknowledged,sampleFile,lastPulseMs,cause,why);
        result.powered=Double.isNaN(powerStart)?0:powerStop-powerStart;
        result.stoppedAt=powerStop;
        result.volts=volts;result.flyA=amps;result.transferA=transferAmps;
        return result;
    }
    private static File side(File sample,String kind){
        return new File(sample.getParentFile(),sample.getName().replace(".csv","-"+kind+".csv"));
    }
    private static End check(Trace tr,Permission permission,double origin){
        boolean stop=!permission.allowed();
        double at=now();
        tr.age=at-tr.start;
        return HomeWatch.check(at-origin,tr.dt,tr.age,stop);
    }
    private static String detail(End cause,Trace tr,Permission permission){
        if(cause==End.OPERATOR)return permission.reason;
        if(cause==End.TIME_LIMIT)return "Session expired";
        return (tr.dt<=0||tr.dt>HomeWatch.LOOP?"Loop watchdog 250 ms":"Stale I/O watchdog 100 ms")
            +" at "+tr.phase+" dt_ms="+tr.dt*1000+" age_ms="+tr.age*1000;
    }
    private static String clean(String s){return s.replace(',',';').replace('\n',' ');}
    private static void event(StringBuilder w,int pulse,String event,double before,double after,String status){
        event(w,pulse,event,before,after,status,"",0,Double.NaN,Double.NaN,Double.NaN);
    }
    private static void event(StringBuilder w,int pulse,String event,double before,double after,String status,
            String association,int index,double duration,double capError,double recovery){
        w.append(pulse).append(',').append(event).append(',').append(before).append(',').append(after)
            .append(',').append(clean(status)).append(',').append(HomeWatch.VERSION).append(',').append(association)
            .append(',').append(index).append(',').append(duration).append(',').append(capError).append(',').append(recovery).append('\n');
    }
    private static void flush(File f,StringBuilder data)throws IOException{
        try(BufferedWriter out=new BufferedWriter(new FileWriter(f))){out.write(data.toString());}
    }
    private static void row(StringBuilder out,Object... cells){
        for(int i=0;i<cells.length;i++){if(i>0)out.append(',');out.append(cells[i]);}
        out.append('\n');
    }
}
