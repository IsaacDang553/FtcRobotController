package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Unloaded diagnostic. Operator-commanded low-duty forward drive only in trial 2; never controls feeder. */
@TeleOp(name="V9.2 - Concurrent Load",group="Diagnostics")
public final class ConcurrentLoadLab extends LinearOpMode {
    private static final double[] TARGET={2250,2250};
    private static final double DRIVE_SECONDS=12, TOTAL_SECONDS=17;
    // Advances only after a stable run, completed motor cleanup and saved CSV.
    static final class Progress {
        private int completed=0;
        int index(){return Math.min(completed,TARGET.length-1);}
        int count(){return completed;}
        boolean done(){return completed==TARGET.length;}
        void record(boolean stable,boolean restored,boolean saved){
            if(!done()&&stable&&restored&&saved)completed++;
        }
    }
    private final Progress progress=new Progress();
    private static final double TRIM=0.03231;
    private static final String[] NAMES={"frontRight","backRight","backLeft","frontLeft"};
    private static final DcMotorSimple.Direction[] DIRS={DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.FORWARD,DcMotorSimple.Direction.REVERSE};
    static double driveCommand(int index,double t,double stick,boolean held){
        return held&&index==1&&Double.isFinite(t)&&t>=2&&t<4&&Double.isFinite(stick)&&stick<=-.5?.20:0;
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
            telemetry.addData("Next preset",progress.done()?"All complete - export":(progress.index()==0?"1/2 | stationary baseline":"2/2 | drive forward during 2-4 s"));
            telemetry.addData("Armed / locked",armed+" / "+locked);
            telemetry.addLine("Verify assembly speed/thermal ratings, wheel mapping and clear floor before arming.");
            telemetry.addData("Last target / result","%.0f / %s",lastTarget,status);
            telemetry.addData("Peak / ready s","%.0f / %.2f",peak,readyAt);
            telemetry.addData("Saved / CSV",saved+" / "+filename);
            telemetry.addData("Peak A / min V / limited s","%.2f / %.2f / %.2f",peakAmps,minVolts,saturatedSeconds);
            telemetry.addLine("Trial 2: push left stick forward during 2-4s ONLY; release to stop drive.");
            telemetry.addData("Completed presets","%d/2",progress.count());
            telemetry.addLine("Wait for full stop; release RB, then press Y and hold RB for next trial.");
            telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private double rpm(DcMotorEx m){return m.getVelocity()*60/AdvancedSettings.WHEEL_TICKS_PER_REV;}
    private void trial(){
        if(progress.done()||locked)return;
        final int index=progress.index();
        lastTarget=TARGET[index];
        boolean stable=false,restored=true,csvSaved=false;
        DcMotorEx m=null; DcMotor.RunMode oldMode=null; DcMotor.ZeroPowerBehavior oldZero=null; DcMotorSimple.Direction oldDir=null;
        BufferedWriter out=null;status="Running";filename="None";peak=0;readyAt=Double.NaN;peakAmps=0;minVolts=Double.NaN;saturatedSeconds=0;
        final double usedTrim=TRIM;
        DcMotorEx[] wheels=new DcMotorEx[4]; DcMotor.RunMode[] modes=new DcMotor.RunMode[4];
        DcMotor.ZeroPowerBehavior[] zeros=new DcMotor.ZeroPowerBehavior[4]; DcMotorSimple.Direction[] dirs=new DcMotorSimple.Direction[4];
        double driveDuty=0, driveSeconds=0;
        AdaptiveFeedforwardPI pi=new AdaptiveFeedforwardPI(usedTrim);
        
        try{
            if(!held()){status="Abort: release/STOP";return;}
            DcMotorEx motor=hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());
            if(Math.abs(gamepad1.left_stick_y)>.1){status="Not started: neutral stick required";return;}
            // Preflight every motor before touching configuration. Legacy names match archived MecanumDrive.
            DcMotorEx[] found=new DcMotorEx[4];
            DcMotorEx feeder=hardwareMap.get(DcMotorEx.class,"transfer");
            if(samePort(feeder,motor))throw new IllegalStateException("Feeder aliases flywheel");
            for(int i=0;i<4;i++){
                found[i]=hardwareMap.get(DcMotorEx.class,NAMES[i]);
                if(samePort(found[i],motor)||samePort(found[i],feeder))throw new IllegalStateException("Motor alias");
                for(int j=0;j<i;j++)if(samePort(found[i],found[j]))throw new IllegalStateException("Duplicate wheel port");
                if(!Double.isFinite(found[i].getVelocity())||Math.abs(found[i].getVelocity())>50)throw new IllegalStateException("Drive not stopped");
            }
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
            File f=File.createTempFile("FlywheelLab-Concurrent92-",".csv",dir);
            filename=f.getName();out=new BufferedWriter(new FileWriter(f));
            out.write("profile,preset,target_rpm,event,t_s,duty_applied,rpm,filtered_rpm,volts,amps,ready,first_ready_s,status,voltage_limit,at_limit,limited_s,ff_voltage,trim_v,drive_duty,drive_seconds,frontRight_a,backRight_a,backLeft_a,frontLeft_a,frontRight_ticks_s,backRight_ticks_s,backLeft_ticks_s,frontLeft_ticks_s\n");out.flush();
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
                if(driveDuty>0&&dt>0&&dt<=.25)driveSeconds+=dt;
                // Cut motion before logging/telemetry when operator releases stick or window ends.
                if(driveCommand(index,t,gamepad1.left_stick_y,held())==0)for(DcMotorEx d:wheels)d.setPower(0);
                if(Double.isFinite(raw))peak=Math.max(peak,raw);
                if(Double.isFinite(amp))peakAmps=Math.max(peakAmps,amp);
                if(Double.isFinite(v))minVolts=Double.isNaN(minVolts)?v:Math.min(minVolts,v);
                double limit=AdaptiveFeedforwardPI.limit(TARGET[index],v);
                boolean atLimit=t<DRIVE_SECONDS&&applied>0&&applied*v>=limit-.03; // Prior sample command, current observed supply.
                if(atLimit&&dt>0&&dt<=.25)saturatedSeconds+=dt;
                if(!held())status="Abort: release/STOP";
                else if(!Double.isFinite(v)||v<11.5||v>16)status="Abort: voltage guard";
                else if(!Double.isFinite(raw)||raw< -100||Math.abs(raw)>=Math.min(TARGET[index]==2200?2300:2350,AdvancedSettings.MAX_WHEEL_RPM))status="Abort: RPM guard";
                else if(!Double.isFinite(amp)||amp<0||amp>=7.5)status="Abort: current guard";
                else if(driveFault||!Double.isFinite(driveAmps)||driveAmps+amp>=10)status="Abort: combined current or drive sensor guard";
                else if(dt>.25)status="Abort: loop timing guard";
                else if(t>2.0&&t<DRIVE_SECONDS&&applied>.30&&raw<100)status="Abort: no speed guard";
                if(amp>=6){if(Double.isNaN(overSince))overSince=t;else if(t-overSince>=.25)status="Abort: sustained current guard";}else overSince=Double.NaN;
                if(Double.isFinite(raw))filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-Math.max(0,dt)/.12));
                if(t<DRIVE_SECONDS&&Math.abs(filtered-TARGET[index])<=60&&Math.abs(raw-TARGET[index])<=100){
                    if(Double.isNaN(stableSince))stableSince=t;
                    ready=t-stableSince>=.5;
                    if(ready&&Double.isNaN(readyAt))readyAt=t;
                }else{stableSince=Double.NaN;ready=false;}
                if(t<DRIVE_SECONDS)stableAtCut=ready;

                if(status.equals("Running")&&t>=TOTAL_SECONDS)status=stableAtCut&&(index==0||driveSeconds>=1.0)?"Duration reached - stable":"Duration reached - not stable or insufficient drive";
                boolean end=!status.equals("Running");
                if(end||t>=DRIVE_SECONDS){m.setPower(0);for(DcMotorEx d:wheels)d.setPower(0);}
                out.write(String.format(Locale.US,"CONCURRENT_LOAD_V92,%d,%.0f,%s,%.6f,%.5f,%.3f,%.3f,%.3f,%.3f,%b,%.4f,\"%s\",%.4f,%b,%.4f,%.5f,%.5f,%.5f,%.5f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f%n",
                    index+1,TARGET[index],end?"final":t<DRIVE_SECONDS?"drive":"coast",t,applied,raw,filtered,v,amp,ready,readyAt,status,limit,atLimit,saturatedSeconds,AdaptiveFeedforwardPI.feedforward(TARGET[index])+usedTrim,usedTrim,driveDuty,driveSeconds,amps[0],amps[1],amps[2],amps[3],velocities[0],velocities[1],velocities[2],velocities[3]));out.flush();
                if(end){
                    stable=status.equals("Duration reached - stable");
                    // Commit the pass only after motor restoration and successful CSV close.
                    if(status.contains("guard")||status.startsWith("Duration reached - not stable"))locked=true;
                    break;
                }
                applied=t<DRIVE_SECONDS?pi.update(TARGET[index],filtered,v,Math.max(.001,dt)):0;
                if(!held()||(System.nanoTime()-start)*1e-9-t>.25){m.setPower(0);for(DcMotorEx d:wheels)d.setPower(0);status="Abort: release/STOP or stale sample";break;}
                // No automatic motion. Re-evaluate deadman/stick after I/O; wheel power is capped.
                driveDuty=driveCommand(index,(System.nanoTime()-start)*1e-9,gamepad1.left_stick_y,held());
                for(DcMotorEx d:wheels)d.setPower(driveDuty);
                m.setPower(applied);last=t;
                telemetry.addData("Target / RPM","%.0f / %.0f",TARGET[index],raw);
                telemetry.addData("Drive window 2-4s / duty / A", "%d / %.2f / %.2f",index+1,driveDuty,driveAmps);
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

            progress.record(committed,restored,csvSaved);
        }
    }
}
