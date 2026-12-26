package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Unloaded diagnostic. Never controls the feeder or drivetrain. */
@TeleOp(name="V8.4 - Competition Speed Lab",group="Diagnostics")
public final class CompetitionSpeedLab extends LinearOpMode {
    private static final double[] TARGET={2000,2000,2100,2100};
    private static final double DRIVE_SECONDS=12, TOTAL_SECONDS=17;
    private final boolean[] passed=new boolean[TARGET.length];
    private int index=0,saved=0; private boolean locked=false,armed=false,advance=false;
    private String status="Ready",filename="None";
    private double peak=0,readyAt=Double.NaN,peakAmps=0,minVolts=Double.NaN,saturatedSeconds=0;
    private int completedLow(){return (passed[0]?1:0)+(passed[1]?1:0);}
    @Override public void runOpMode(){
        waitForStart();
        boolean rb=gamepad1.right_bumper,x=gamepad1.x,y=gamepad1.y;
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r){
                if(gamepad1.x&&!x&&advance){if(index<TARGET.length-1)index++;else status="All four presets complete - export data";advance=false;armed=false;}
                // No manual forward skipping: X requires a successful completed trial.
                // Repeats use the current preset; no manual backward navigation.
                if(gamepad1.y&&!y&&!locked&&!passed[TARGET.length-1])armed=!armed;
            }
            if(r&&!rb&&armed&&!locked&&!passed[TARGET.length-1]&&!gamepad1.back){armed=false;advance=false;trial();}
            rb=gamepad1.right_bumper;x=gamepad1.x;y=gamepad1.y;
            telemetry.addLine("UNLOADED ONLY | Y confirm | hold RB | X next after pass | BACK abort");
            telemetry.addData("Preset","%d/4 | %.0f RPM",index+1,TARGET[index]);
            telemetry.addData("Armed / locked",armed+" / "+locked);
            telemetry.addData("Stable 2000 trials",completedLow()+" / 2");
            telemetry.addData("2100 RPM",completedLow()>=2?"Unlocked":"Blocked - finish two stable 2000 trials");
            telemetry.addData("Result",status);telemetry.addData("Peak / ready s","%.0f / %.2f",peak,readyAt);
            telemetry.addData("Saved / CSV",saved+" / "+filename);
            telemetry.addData("Peak A / min V / limited s","%.2f / %.2f / %.2f",peakAmps,minVolts,saturatedSeconds);
            telemetry.addData("Completed presets","%d/4",(passed[0]?1:0)+(passed[1]?1:0)+(passed[2]?1:0)+(passed[3]?1:0));
            telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private double rpm(DcMotorEx m){return m.getVelocity()*60/AdvancedSettings.WHEEL_TICKS_PER_REV;}
    private void trial(){
        if(index>=2&&completedLow()<2){status="Blocked: complete two stable 2000 RPM trials first";return;}
        DcMotorEx m=null; DcMotor.RunMode oldMode=null; DcMotor.ZeroPowerBehavior oldZero=null; DcMotorSimple.Direction oldDir=null;
        BufferedWriter out=null;status="Running";filename="None";peak=0;readyAt=Double.NaN;peakAmps=0;minVolts=Double.NaN;saturatedSeconds=0;
        CompetitionSpeedPI pi=new CompetitionSpeedPI();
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
            if(!Double.isFinite(v0)||v0<12.2||v0>16){status="Not started: battery outside test start range (12.2-16 V)";return;}
            if(!Double.isFinite(s0)||Math.abs(s0)>50){status="Not started: wait for full stop";return;}
            m=motor;oldMode=m.getMode();oldZero=m.getZeroPowerBehavior();oldDir=m.getDirection();
            m.setPower(0);m.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            File dir=AppUtil.ROBOT_DATA_DIR;
            if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
            File f=File.createTempFile("FlywheelLab-ModelPI84-",".csv",dir);
            filename=f.getName();out=new BufferedWriter(new FileWriter(f));
            out.write("profile,preset,target_rpm,event,t_s,duty_applied,rpm,filtered_rpm,volts,amps,ready,first_ready_s,status,voltage_limit,at_limit,limited_s\n");out.flush();
            long start=System.nanoTime();double last=0,applied=0,filtered=0,stableSince=Double.NaN,overSince=Double.NaN;
            boolean ready=false,stableAtCut=false;
            while(true){
                double t=(System.nanoTime()-start)*1e-9,dt=t-last,raw=rpm(m),v=battery.getVoltage(),amp=m.getCurrent(CurrentUnit.AMPS);
                if(Double.isFinite(raw))peak=Math.max(peak,raw);
                if(Double.isFinite(amp))peakAmps=Math.max(peakAmps,amp);
                if(Double.isFinite(v))minVolts=Double.isNaN(minVolts)?v:Math.min(minVolts,v);
                double limit=Math.min(CompetitionSpeedPI.MAX_V,CompetitionSpeedPI.MAX_DUTY*v);
                boolean atLimit=t<DRIVE_SECONDS&&applied>0&&applied*v>=limit-.03; // Prior sample command, current observed supply.
                if(atLimit&&dt>0&&dt<=.25)saturatedSeconds+=dt;
                if(!held())status="Abort: release/STOP";
                else if(!Double.isFinite(v)||v<10.8||v>16)status="Abort: voltage guard";
                else if(!Double.isFinite(raw)||raw< -100||Math.abs(raw)>=Math.min(2200,AdvancedSettings.MAX_WHEEL_RPM))status="Abort: RPM guard";
                else if(!Double.isFinite(amp)||amp>=7.5)status="Abort: current guard";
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
                if(status.equals("Running")&&t>=TOTAL_SECONDS)status=stableAtCut?"Duration reached - stable":"Duration reached - not stable";
                boolean end=!status.equals("Running");
                if(end||t>=DRIVE_SECONDS)m.setPower(0);
                out.write(String.format(Locale.US,"MODEL_PI_V84,%d,%.0f,%s,%.6f,%.5f,%.3f,%.3f,%.3f,%.3f,%b,%.4f,\"%s\",%.4f,%b,%.4f%n",
                    index+1,TARGET[index],end?"final":t<DRIVE_SECONDS?"drive":"coast",t,applied,raw,filtered,v,amp,ready,readyAt,status,limit,atLimit,saturatedSeconds));out.flush();
                if(end){
                    advance=status.equals("Duration reached - stable");
                    // Commit the pass only after motor restoration and successful CSV close.
                    if(status.contains("guard"))locked=true;
                    break;
                }
                applied=t<DRIVE_SECONDS?pi.update(TARGET[index],filtered,v,Math.max(.001,dt)):0;
                if(!held()){m.setPower(0);status="Abort: release/STOP";break;}
                m.setPower(applied);last=t;
                telemetry.addData("Target / RPM","%.0f / %.0f",TARGET[index],raw);
                telemetry.addData("Filtered / ready","%.0f / %b",filtered,ready);
                telemetry.addData("Duty / V / A","%.1f%% / %.2f / %.2f",100*applied,v,amp);
                telemetry.addData("Time","%.1f / %.0f s",t,TOTAL_SECONDS);
                telemetry.addData("Voltage cap / limited s","%.2f / %.2f",limit,saturatedSeconds);
                telemetry.addLine("Release RB or BACK to stop; wheel coasts.");telemetry.update();sleep(35);
            }
        }catch(Exception e){status="Abort: "+e.getMessage();locked=true;advance=false;}
        finally{
            if(m!=null){
                try{m.setPower(0);}catch(RuntimeException e){status+="; stop failed";locked=true;advance=false;}
                try{if(oldMode!=null&&oldMode!=DcMotor.RunMode.STOP_AND_RESET_ENCODER)m.setMode(oldMode);
                    if(oldDir!=null)m.setDirection(oldDir);if(oldZero!=null)m.setZeroPowerBehavior(oldZero);m.setPower(0);
                }catch(RuntimeException e){status+="; restore failed";locked=true;advance=false;}
            }
            if(out!=null)try{out.close();saved++;}catch(IOException e){status+="; CSV close failed";advance=false;}
            else advance=false;
            if(advance&&!locked&&status.equals("Duration reached - stable")){passed[index]=true;}else advance=false;
        }
    }
}
