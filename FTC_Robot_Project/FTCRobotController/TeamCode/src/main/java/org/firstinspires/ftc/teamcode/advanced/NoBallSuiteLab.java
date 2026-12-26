package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Unloaded diagnostic. Operator-commanded low-duty forward drive only in designated presets; never controls feeder. */
@TeleOp(name="V9.3 - No Ball Suite",group="Diagnostics")
public final class NoBallSuiteLab extends LinearOpMode {
    private static final double TARGET=2250;
    static final String[] PRESETS={"Stationary baseline", "Spin-up drive 1", "Spin-up drive 2", "Ready-state drive 1", "Ready-state drive 2", "Recovery + encoder observation"};
    static boolean early(int i){return i==1||i==2;}
    static boolean late(int i){return i==3||i==4;}
    static boolean motion(int i){return early(i)||late(i);}
    static boolean pulseTrial(int i){return i==5;}
    static double powered(int i){return i<=2?12:20.5;}
    static double windowStart(int i){return early(i)?2:12;}
    static double windowEnd(int i){return windowStart(i)+2;}
    static boolean pulse(int i,double t){return pulseTrial(i)&&t>=12&&t<12.5;}
    // Advances only after stable saved runs; no auto motor start.
    static final class Progress {
        private int completed=0;
        int index(){return Math.min(completed,PRESETS.length-1);}
        int count(){return completed;}
        boolean done(){return completed==PRESETS.length;}
        void record(boolean stable,boolean restored,boolean saved){
            if(!done()&&stable&&restored&&saved)completed++;
        }
    }
    private final Progress progress=new Progress();
    private static final double TRIM=0.03231;
    private static final String[] NAMES={"frontRight","backRight","backLeft","frontLeft"};
    private static final DcMotorSimple.Direction[] DIRS={DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.REVERSE};
    static double driveCommand(int index,double t,double stick,boolean held,boolean lateAuthorized){
        return held&&motion(index)&&(!late(index)||lateAuthorized)&&Double.isFinite(t)&&t>=windowStart(index)&&t<windowEnd(index)&&Double.isFinite(stick)&&stick<=-.5?.20:0;
    }
    static boolean samePort(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private int saved=0; private boolean locked=false,armed=false;
    private String status="Ready",filename="None";
    private double peak=0,readyAt=Double.NaN,peakAmps=0,minVolts=Double.NaN,saturatedSeconds=0,lastTarget=0;
    @Override public void runOpMode(){
        waitForStart();
        boolean rb=gamepad1.right_bumper,y=gamepad1.y;
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r&&gamepad1.y&&!y&&!locked&&!progress.done())armed=!armed;
            if(r&&!rb&&armed&&!locked&&!progress.done()&&!gamepad1.back){armed=false;trial();}
            if(gamepad1.back)armed=false;
            rb=gamepad1.right_bumper;y=gamepad1.y;
            telemetry.addLine("UNLOADED | Y confirm clear area & hardware | hold RB | BACK abort");
            telemetry.addData("Next preset",progress.done()?"All complete - export":((progress.index()+1)+"/6 | "+PRESETS[progress.index()]));
            telemetry.addData("Armed / locked",armed+" / "+locked);
            telemetry.addLine("Verify assembly speed/thermal ratings, wheel mapping and clear floor before arming.");
            telemetry.addData("Last target / result","%.0f / %s",lastTarget,status);
            telemetry.addData("Peak / ready s","%.0f / %.2f",peak,readyAt);
            telemetry.addData("Saved / CSV",saved+" / "+filename);
            telemetry.addData("Peak A / min V / limited s","%.2f / %.2f / %.2f",peakAmps,minVolts,saturatedSeconds);
            telemetry.addLine("Drive presets: push left stick forward only in displayed window. Others: neutral.");
            telemetry.addData("Completed presets","%d/6",progress.count());
            telemetry.addLine("Wait for full stop; release RB, then press Y and hold RB for next trial.");
            telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private double rpm(DcMotorEx m){return m.getVelocity()*60/AdvancedSettings.WHEEL_TICKS_PER_REV;}
    private void trial(){
        if(progress.done()||locked)return;
        final int index=progress.index();
        lastTarget=TARGET;
        final double DRIVE_SECONDS=powered(index),TOTAL_SECONDS=DRIVE_SECONDS+5;
        boolean stable=false,restored=true,csvSaved=false;
        DcMotorEx m=null; DcMotor.RunMode oldMode=null; DcMotor.ZeroPowerBehavior oldZero=null; DcMotorSimple.Direction oldDir=null;
        BufferedWriter out=null;status="Running";filename="None";peak=0;readyAt=Double.NaN;peakAmps=0;minVolts=Double.NaN;saturatedSeconds=0;
        final double usedTrim=TRIM;
        DcMotorEx[] wheels=new DcMotorEx[4]; DcMotor.RunMode[] modes=new DcMotor.RunMode[4];
        DcMotor.ZeroPowerBehavior[] zeros=new DcMotor.ZeroPowerBehavior[4]; DcMotorSimple.Direction[] dirs=new DcMotorSimple.Direction[4];
        double driveDuty=0, driveSeconds=0;
        boolean lateAuthorized=false, pulseStarted=false; double pulseDuty=0, pulseBase=Double.NaN, pulseMin=Double.NaN, recovered=Double.NaN;
        double lastDriveStart=Double.NaN,lastDriveEnd=Double.NaN;
        EncoderSlopeEstimate observer=new EncoderSlopeEstimate();
        FeedforwardTrialLearner learner=new FeedforwardTrialLearner();
        NoBallSuitePI pi=new NoBallSuitePI(usedTrim);
        
        try{
            if(!held()){status="Abort: release/STOP";return;}
            DcMotorEx motor=hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());
            if(Math.abs(gamepad1.left_stick_y)>.1){status="Not started: neutral stick required";return;}
            // Preflight every motor before touching configuration. Legacy names match archived MecanumDrive.
            DcMotorEx[] found=new DcMotorEx[4];
            DcMotorEx feeder=hardwareMap.get(DcMotorEx.class,"transfer");
            if(samePort(feeder,motor))throw new IllegalStateException("Feeder aliases flywheel");
            if(!Double.isFinite(feeder.getPower())||Math.abs(feeder.getPower())>1e-6||!Double.isFinite(feeder.getVelocity())||Math.abs(feeder.getVelocity())>50)throw new IllegalStateException("Feeder not stopped");
            for(int i=0;i<4;i++){
                found[i]=hardwareMap.get(DcMotorEx.class,NAMES[i]);
                if(samePort(found[i],motor)||samePort(found[i],feeder))throw new IllegalStateException("Motor alias");
                for(int j=0;j<i;j++)if(samePort(found[i],found[j]))throw new IllegalStateException("Duplicate wheel port");
                if(!Double.isFinite(found[i].getVelocity())||Math.abs(found[i].getVelocity())>50)throw new IllegalStateException("Drive not stopped");
            }
            if(!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<=2250)throw new IllegalStateException("Configured RPM limit incompatible");
            if(!Double.isFinite(AdvancedSettings.WHEEL_TICKS_PER_REV)||AdvancedSettings.WHEEL_TICKS_PER_REV!=28.0)
                throw new IllegalStateException("Encoder scale differs from identification");
            VoltageSensor battery=hardwareMap.voltageSensor.iterator().next();
            double v0=battery.getVoltage(),s0=rpm(motor);
            if(!Double.isFinite(v0)||v0<12.4||v0>16){status="Not started: battery outside test start range (12.4-16 V)";return;}
            if(!Double.isFinite(s0)||Math.abs(s0)>50){status="Not started: wait for full stop";return;}
            for(int i=0;i<4;i++){
                DcMotorEx d=found[i]; modes[i]=d.getMode(); zeros[i]=d.getZeroPowerBehavior(); dirs[i]=d.getDirection();
                wheels[i]=d; d.setPower(0);d.setDirection(DIRS[i]);d.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);d.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            }
            m=motor;oldMode=m.getMode();oldZero=m.getZeroPowerBehavior();oldDir=m.getDirection();
            m.setPower(0);m.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            File dir=AppUtil.ROBOT_DATA_DIR;
            if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
            File f=File.createTempFile("FlywheelLab-NoBall93-",".csv",dir);
            filename=f.getName();out=new BufferedWriter(new FileWriter(f));
            out.write("profile,preset,target_rpm,event,t_s,duty_applied,rpm,filtered_rpm,volts,amps,ready,first_ready_s,status,voltage_limit,at_limit,limited_s,ff_voltage,trim_v,drive_duty,drive_seconds,frontRight_a,backRight_a,backLeft_a,frontLeft_a,frontRight_ticks_s,backRight_ticks_s,backLeft_ticks_s,frontLeft_ticks_s,encoder_count,regression_rpm,headroom_v,ff_shadow_estimate_v,ff_shadow_count,pulse_base_rpm,pulse_min_rpm,recovered_s,drive_start_s,drive_end_s\n");out.flush();
            long start=System.nanoTime();double last=0,applied=0,filtered=0,stableSince=Double.NaN,overSince=Double.NaN;
            boolean ready=false,stableAtCut=false;
            double[] amps=new double[4], velocities=new double[4];
            while(true){
                double t=(System.nanoTime()-start)*1e-9,dt=t-last,raw=rpm(m),v=battery.getVoltage(),amp=m.getCurrent(CurrentUnit.AMPS);
                boolean driveFault=false;double driveAmps=0;
                for(int i=0;i<4;i++){
                    amps[i]=wheels[i].getCurrent(CurrentUnit.AMPS);velocities[i]=wheels[i].getVelocity();
                    if(!Double.isFinite(amps[i])||amps[i]<0||amps[i]>=3.0||!Double.isFinite(velocities[i]))driveFault=true;
                    driveAmps+=amps[i];
                }
                if(driveDuty>0&&dt>0&&dt<=.25){driveSeconds+=dt;lastDriveEnd=t;}
                // Cut motion before logging/telemetry when operator releases stick or window ends.
                if(driveCommand(index,t,gamepad1.left_stick_y,held(),lateAuthorized)==0)for(DcMotorEx d:wheels)d.setPower(0);
                if(Double.isFinite(raw))peak=Math.max(peak,raw);
                if(Double.isFinite(amp))peakAmps=Math.max(peakAmps,amp);
                if(Double.isFinite(v))minVolts=Double.isNaN(minVolts)?v:Math.min(minVolts,v);
                double limit=NoBallSuitePI.limit(TARGET,v);
                boolean atLimit=t<DRIVE_SECONDS&&applied>0&&applied*v>=limit-.03; // Prior sample command, current observed supply.
                if(atLimit&&dt>0&&dt<=.25)saturatedSeconds+=dt;
                if(!held())status="Abort: release/STOP";
                else if(!Double.isFinite(v)||v<11.5||v>16)status="Abort: voltage guard";
                else if(!Double.isFinite(raw)||raw< -100||Math.abs(raw)>=Math.min(2350,AdvancedSettings.MAX_WHEEL_RPM))status="Abort: RPM guard";
                else if(!Double.isFinite(amp)||amp<0||amp>=7.5)status="Abort: current guard";
                else if(driveFault||!Double.isFinite(driveAmps)||driveAmps+amp>=10)status="Abort: combined current or drive sensor guard";
                else if(dt>.25)status="Abort: loop timing guard";
                else if(t>2.0&&t<DRIVE_SECONDS&&applied>.30&&raw<100)status="Abort: no speed guard";
                if(amp>=6&&status.equals("Running")){if(Double.isNaN(overSince))overSince=t;else if(t-overSince>=.25)status="Abort: sustained current guard";}else overSince=Double.NaN;
                if(Double.isFinite(raw))filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-Math.max(0,dt)/.12));
                int encoder=m.getCurrentPosition();
                double regression=observer.update(t,encoder);
                double headroom=limit-(NoBallSuitePI.feedforward(TARGET)+usedTrim);
                boolean inPulse=pulse(index,t);
                if(late(index)&&t>=12&&!lateAuthorized&&status.equals("Running")){
                    if(t>=14||!ready||Math.abs(filtered-TARGET)>60||Math.abs(raw-TARGET)>100)status="Abort: late drive baseline not ready";
                    else lateAuthorized=true;
                }
                if(pulseTrial(index)&&t>=12&&!pulseStarted&&status.equals("Running")){
                    if(!inPulse||!ready||Math.abs(filtered-TARGET)>60||Math.abs(raw-TARGET)>100)status="Abort: pulse baseline not ready";
                    else {pulseStarted=true;pulseDuty=.70*applied;pulseBase=filtered;pulseMin=filtered;}
                    stableSince=Double.NaN;ready=false;
                }
                if(!inPulse&&t<DRIVE_SECONDS&&Math.abs(filtered-TARGET)<=60&&Math.abs(raw-TARGET)<=100){
                    if(Double.isNaN(stableSince))stableSince=t;
                    ready=t-stableSince>=.5;
                    if(ready&&Double.isNaN(readyAt))readyAt=t;
                }else{stableSince=Double.NaN;ready=false;}
                if(t<DRIVE_SECONDS)stableAtCut=ready;
                if(pulseStarted&&t<DRIVE_SECONDS&&Double.isNaN(recovered)){
                    pulseMin=Math.min(pulseMin,filtered);
                    if(t>=12.5&&ready)recovered=t-12.5;
                }
                learner.observe(t,filtered,raw,applied,v,ready);

                if(status.equals("Running")&&t>=TOTAL_SECONDS)status=stableAtCut&&(!motion(index)||driveSeconds>=1.0)&&(!pulseTrial(index)||pulseStarted&&Double.isFinite(recovered))?"Duration reached - stable":"Duration reached - not stable or insufficient drive";
                boolean end=!status.equals("Running");
                if(end||t>=DRIVE_SECONDS){m.setPower(0);for(DcMotorEx d:wheels)d.setPower(0);}
                out.write(String.format(Locale.US,"NO_BALL_SUITE_V93,%d,%.0f,%s,%.6f,%.5f,%.3f,%.3f,%.3f,%.3f,%b,%.4f,\"%s\",%.4f,%b,%.4f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%d,%.3f,%.4f,%.5f,%d,%.3f,%.3f,%.4f,%.4f,%.4f%n",
                    index+1,TARGET,end?"final":t>=DRIVE_SECONDS?"coast":inPulse?"pulse":pulseStarted?"recovery":driveDuty>0?"drive_load":"regulate",t,applied,raw,filtered,v,amp,ready,readyAt,status,limit,atLimit,saturatedSeconds,NoBallSuitePI.feedforward(TARGET)+usedTrim,usedTrim,driveDuty,driveSeconds,amps[0],amps[1],amps[2],amps[3],velocities[0],velocities[1],velocities[2],velocities[3],encoder,regression,headroom,learner.estimate(),learner.count(),pulseBase,pulseMin,recovered,lastDriveStart,lastDriveEnd));out.flush();
                if(end){
                    stable=status.equals("Duration reached - stable");
                    // Commit the pass only after motor restoration and successful CSV close.
                    if(status.contains("guard")||status.startsWith("Duration reached - not stable"))locked=true;
                    break;
                }
                if(inPulse){applied=Math.min(pulseDuty,limit/v);pi.trackReducedOutput(applied,v);}
                else applied=t<DRIVE_SECONDS?pi.update(TARGET,filtered,v,Math.max(.001,dt)):0;
                if(!held()||(System.nanoTime()-start)*1e-9-t>.25){m.setPower(0);for(DcMotorEx d:wheels)d.setPower(0);status="Abort: release/STOP or stale sample";break;}
                // No automatic motion. Re-evaluate deadman/stick after I/O; wheel power is capped.
                double commandTime=(System.nanoTime()-start)*1e-9;
                driveDuty=driveCommand(index,commandTime,gamepad1.left_stick_y,held(),lateAuthorized);
                if(driveDuty>0&&Double.isNaN(lastDriveStart))lastDriveStart=commandTime;
                // No stale powered command after a phase boundary.
                if(commandTime>=DRIVE_SECONDS){applied=0;driveDuty=0;}
                if(!held()){m.setPower(0);for(DcMotorEx d:wheels)d.setPower(0);status="Abort: release/STOP";break;}
                for(DcMotorEx d:wheels)d.setPower(driveDuty);
                m.setPower(applied);last=t;
                telemetry.addData("Target / RPM","%.0f / %.0f",TARGET,raw);
                telemetry.addData("Preset",PRESETS[index]);
                telemetry.addData("Drive window",motion(index)?String.format(Locale.US,"%.0f-%.0fs | %s",windowStart(index),windowEnd(index),t>=windowStart(index)&&t<windowEnd(index)?"PUSH FORWARD":"NEUTRAL"):"NONE - neutral");
                telemetry.addData("Drive duty / A", "%.2f / %.2f",driveDuty,driveAmps);
                telemetry.addData("Shadow RPM / voltage headroom", "%.1f / %.3f",regression,headroom);
                telemetry.addData("Shadow learning samples",learner.count());
                telemetry.addData("Filtered / ready","%.0f / %b",filtered,ready);
                telemetry.addData("Duty / V / A","%.1f%% / %.2f / %.2f",100*applied,v,amp);
                telemetry.addData("Time","%.1f / %.0f s",t,TOTAL_SECONDS);
                telemetry.addData("Voltage cap / limited s","%.2f / %.2f",limit,saturatedSeconds);
                telemetry.addLine("Release RB or BACK to stop; wheel coasts.");telemetry.update();sleep(35);
            }
        }catch(Exception e){status="Abort: "+e.getMessage();locked=true;restored=false;}
        finally{
            for(DcMotorEx d:wheels)if(d!=null)try{d.setPower(0);}catch(RuntimeException e){locked=true;restored=false;status+="; wheel stop failed";}
            if(m!=null){
                try{m.setPower(0);}catch(RuntimeException e){status+="; stop failed";locked=true;restored=false;}
                try{if(oldMode!=null&&oldMode!=DcMotor.RunMode.STOP_AND_RESET_ENCODER)m.setMode(oldMode);
                    if(oldDir!=null)m.setDirection(oldDir);if(oldZero!=null)m.setZeroPowerBehavior(oldZero);m.setPower(0);
                }catch(RuntimeException e){status+="; restore failed";locked=true;restored=false;}
            }
            for(int i=0;i<4;i++)if(wheels[i]!=null)try{
                DcMotorEx d=wheels[i];if(modes[i]!=DcMotor.RunMode.STOP_AND_RESET_ENCODER)d.setMode(modes[i]);d.setDirection(dirs[i]);d.setZeroPowerBehavior(zeros[i]);d.setPower(0);
            }catch(RuntimeException e){locked=true;restored=false;status+="; wheel restore failed";}
            if(out!=null)try{out.close();saved++;csvSaved=true;}catch(IOException e){status+="; CSV close failed";locked=true;}
            if(out!=null&&status.startsWith("Abort:"))locked=true;
            boolean committed=stable&&!locked&&status.equals("Duration reached - stable")&&restored&&csvSaved;

            if(csvSaved){
                File result=new File(AppUtil.ROBOT_DATA_DIR,filename.replace(".csv","-result.csv"));
                try(BufferedWriter report=new BufferedWriter(new FileWriter(result))){
                    report.write("preset,source,committed,restored,status\n");
                    report.write((index+1)+","+filename+","+committed+","+restored+",\""+status.replace("\"","\"\"").replace('\n',' ')+"\"\n");
                }catch(IOException e){committed=false;locked=true;status+="; result save failed";}
            }
            progress.record(committed,restored,csvSaved);
        }
    }
}
