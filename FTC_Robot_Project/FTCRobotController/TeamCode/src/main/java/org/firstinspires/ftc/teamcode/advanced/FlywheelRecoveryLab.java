package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Unloaded diagnostic. Never controls the feeder or drivetrain. */
@TeleOp(name="V8.7 - Recovery Lab",group="Diagnostics")
public final class FlywheelRecoveryLab extends LinearOpMode {
    private static final double[] TARGET={2250,2250};
    private static final double BASELINE_SECONDS=12, PULSE_SECONDS=.5, RECOVERY_SECONDS=8;
    private static final double DRIVE_SECONDS=BASELINE_SECONDS+PULSE_SECONDS+RECOVERY_SECONDS, TOTAL_SECONDS=DRIVE_SECONDS+5;
    static final class Recovery {
        boolean pulseStarted=false, recoveryStarted=false;
        double pulseDuty=0, firstRecovered=Double.NaN, minimumFiltered=Double.NaN, baselineRPM=Double.NaN;
        boolean beginPulse(boolean baselineReady,double duty,double rpm){
            if(pulseStarted||!baselineReady)return false;
            pulseStarted=true;pulseDuty=.70*duty;baselineRPM=rpm;minimumFiltered=rpm;return true;
        }
        void observe(double t,double rpm,boolean ready){
            if(!pulseStarted||t>=DRIVE_SECONDS)return;
            minimumFiltered=Math.min(minimumFiltered,rpm);
            if(t>=BASELINE_SECONDS+PULSE_SECONDS){recoveryStarted=true;if(ready&&Double.isNaN(firstRecovered))firstRecovered=t-BASELINE_SECONDS-PULSE_SECONDS;}
        }
        boolean passed(boolean stableAtCut){return pulseStarted&&recoveryStarted&&Double.isFinite(firstRecovered)&&stableAtCut;}
    }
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
            telemetry.addLine("UNLOADED ONLY | Y confirm unloaded & hardware verified | hold RB | 30% duty reduction pulse | BACK abort");
            telemetry.addData("Next preset",progress.done()?"All complete - export":String.format(Locale.US,"%d/2 | %.0f RPM",progress.index()+1,TARGET[progress.index()]));
            telemetry.addData("Armed / locked",armed+" / "+locked);
            telemetry.addLine("Verify assembly rating for 2350 motor RPM and possible overshoot before arming.");
            telemetry.addData("Last target / result","%.0f / %s",lastTarget,status);
            telemetry.addData("Peak / ready s","%.0f / %.2f",peak,readyAt);
            telemetry.addData("Saved / CSV",saved+" / "+filename);
            telemetry.addData("Peak A / min V / limited s","%.2f / %.2f / %.2f",peakAmps,minVolts,saturatedSeconds);
            telemetry.addData("Completed presets","%d/4",progress.count());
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
        FlywheelRecoveryPI pi=new FlywheelRecoveryPI();
        try{
            if(!held()){status="Abort: release/STOP";return;}
            DcMotorEx motor=hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());
            for(String name:new String[]{"frontLeft","backLeft","frontRight","backRight"}){
                DcMotorEx d=hardwareMap.tryGet(DcMotorEx.class,name);
                if(d!=null&&d.getController()==motor.getController()&&d.getPortNumber()==motor.getPortNumber())
                    throw new IllegalStateException("Flywheel aliases drive motor");
            }
            if(!Double.isFinite(AdvancedSettings.WHEEL_TICKS_PER_REV)||AdvancedSettings.WHEEL_TICKS_PER_REV!=28.0)
                throw new IllegalStateException("Encoder scale differs from identification");
            VoltageSensor battery=hardwareMap.voltageSensor.iterator().next();
            double v0=battery.getVoltage(),s0=rpm(motor);
            if(!Double.isFinite(v0)||v0<12.4||v0>16){status="Not started: battery outside test start range (12.4-16 V)";return;}
            if(!Double.isFinite(s0)||Math.abs(s0)>50){status="Not started: wait for full stop";return;}
            m=motor;oldMode=m.getMode();oldZero=m.getZeroPowerBehavior();oldDir=m.getDirection();
            m.setPower(0);m.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            File dir=AppUtil.ROBOT_DATA_DIR;
            if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
            File f=File.createTempFile("FlywheelLab-ModelPI87-",".csv",dir);
            filename=f.getName();out=new BufferedWriter(new FileWriter(f));
            out.write("profile,preset,target_rpm,event,t_s,duty_applied,rpm,filtered_rpm,volts,amps,ready,first_ready_s,status,voltage_limit,at_limit,limited_s,baseline_rpm,min_filtered_rpm,recovery_ready_s\n");out.flush();
            long start=System.nanoTime();double last=0,applied=0,filtered=0,stableSince=Double.NaN,overSince=Double.NaN;
            boolean ready=false,stableAtCut=false;
            Recovery recovery=new Recovery();
            while(true){
                double t=(System.nanoTime()-start)*1e-9,dt=t-last,raw=rpm(m),v=battery.getVoltage(),amp=m.getCurrent(CurrentUnit.AMPS);
                if(Double.isFinite(raw))peak=Math.max(peak,raw);
                if(Double.isFinite(amp))peakAmps=Math.max(peakAmps,amp);
                if(Double.isFinite(v))minVolts=Double.isNaN(minVolts)?v:Math.min(minVolts,v);
                double limit=FlywheelRecoveryPI.limit(TARGET[index],v);
                boolean atLimit=t<DRIVE_SECONDS&&applied>0&&applied*v>=limit-.03; // Prior sample command, current observed supply.
                if(atLimit&&dt>0&&dt<=.25)saturatedSeconds+=dt;
                if(!held())status="Abort: release/STOP";
                else if(!Double.isFinite(v)||v<10.8||v>16)status="Abort: voltage guard";
                else if(!Double.isFinite(raw)||raw< -100||Math.abs(raw)>=Math.min(2350,AdvancedSettings.MAX_WHEEL_RPM))status="Abort: RPM guard";
                else if(!Double.isFinite(amp)||amp>=7.5)status="Abort: current guard";
                else if(dt>.25)status="Abort: loop timing guard";
                else if(t>2.0&&t<DRIVE_SECONDS&&applied>.30&&raw<100)status="Abort: no speed guard";
                if(amp>=6){if(Double.isNaN(overSince))overSince=t;else if(t-overSince>=.25)status="Abort: sustained current guard";}else overSince=Double.NaN;
                if(Double.isFinite(raw))filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-Math.max(0,dt)/.12));
                boolean pulse=t>=BASELINE_SECONDS&&t<BASELINE_SECONDS+PULSE_SECONDS;
                if(t>=BASELINE_SECONDS&&!recovery.pulseStarted&&status.equals("Running")){
                    if(!pulse||!recovery.beginPulse(ready&&Math.abs(filtered-TARGET[index])<=60&&Math.abs(raw-TARGET[index])<=100,applied,filtered))
                        status="Abort: baseline not stable";
                    stableSince=Double.NaN;ready=false;
                }
                if(!pulse&&t<DRIVE_SECONDS&&Math.abs(filtered-TARGET[index])<=60&&Math.abs(raw-TARGET[index])<=100){
                    if(Double.isNaN(stableSince))stableSince=t;
                    ready=t-stableSince>=.5;
                    if(ready&&Double.isNaN(readyAt))readyAt=t;
                }else{stableSince=Double.NaN;ready=false;}
                recovery.observe(t,filtered,ready);
                if(t<DRIVE_SECONDS)stableAtCut=ready;
                if(status.equals("Running")&&t>=TOTAL_SECONDS)status=recovery.passed(stableAtCut)?"Duration reached - stable":"Duration reached - not stable";
                boolean end=!status.equals("Running");
                if(end||t>=DRIVE_SECONDS)m.setPower(0);
                out.write(String.format(Locale.US,"MODEL_PI_V87,%d,%.0f,%s,%.6f,%.5f,%.3f,%.3f,%.3f,%.3f,%b,%.4f,\"%s\",%.4f,%b,%.4f,%.3f,%.3f,%.4f%n",
                    index+1,TARGET[index],end?"final":t<BASELINE_SECONDS?"baseline":pulse?"pulse":t<DRIVE_SECONDS?"recover":"coast",t,applied,raw,filtered,v,amp,ready,readyAt,status,limit,atLimit,saturatedSeconds,recovery.baselineRPM,recovery.minimumFiltered,recovery.firstRecovered));out.flush();
                if(end){
                    stable=status.equals("Duration reached - stable");
                    // Commit the pass only after motor restoration and successful CSV close.
                    if(status.contains("guard")||status.equals("Duration reached - not stable"))locked=true;
                    break;
                }
                if(pulse){
                    applied=Math.min(recovery.pulseDuty,limit/v);
                    pi.trackReducedOutput(applied,v);
                }else applied=t<DRIVE_SECONDS?pi.update(TARGET[index],filtered,v,Math.max(.001,dt)):0;
                if(!held()){m.setPower(0);status="Abort: release/STOP";break;}
                m.setPower(applied);last=t;
                telemetry.addData("Target / RPM","%.0f / %.0f",TARGET[index],raw);
                telemetry.addData("Filtered / ready","%.0f / %b",filtered,ready);
                telemetry.addData("Duty / V / A","%.1f%% / %.2f / %.2f",100*applied,v,amp);
                telemetry.addData("Time / phase","%.1f / %.1f s | %s",t,TOTAL_SECONDS,t<BASELINE_SECONDS?"Baseline":pulse?"Reduced output":t<DRIVE_SECONDS?"Recovery":"Coast");
                telemetry.addData("Recovery ready (s)",recovery.firstRecovered);
                telemetry.addData("Voltage cap / limited s","%.2f / %.2f",limit,saturatedSeconds);
                telemetry.addLine("Release RB or BACK to stop; wheel coasts.");telemetry.update();sleep(35);
            }
        }catch(Exception e){status="Abort: "+e.getMessage();locked=true;restored=false;}
        finally{
            if(m!=null){
                try{m.setPower(0);}catch(RuntimeException e){status+="; stop failed";locked=true;restored=false;}
                try{if(oldMode!=null&&oldMode!=DcMotor.RunMode.STOP_AND_RESET_ENCODER)m.setMode(oldMode);
                    if(oldDir!=null)m.setDirection(oldDir);if(oldZero!=null)m.setZeroPowerBehavior(oldZero);m.setPower(0);
                }catch(RuntimeException e){status+="; restore failed";locked=true;restored=false;}
            }
            if(out!=null)try{out.close();saved++;csvSaved=true;}catch(IOException e){status+="; CSV close failed";locked=true;}
            if(out!=null&&status.startsWith("Abort:"))locked=true;
            progress.record(stable&&!locked&&status.equals("Duration reached - stable"),restored,csvSaved);
        }
    }
}
