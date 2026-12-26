package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Unloaded system identification only. Direct duty control bypasses native velocity PIDF. */
@TeleOp(name="V8 - Flywheel Identification Lab",group="Diagnostics")
public final class FlywheelIdentificationLab extends LinearOpMode {
    private static final double[] DUTY={.45,.45,.50,.50};
    private int completed45=0; private double peak45=0; private boolean guardLocked=false;
    private static final double RAMP=.50, DRIVE_SECONDS=10.0, TOTAL=15.0, MIN_V=10.8, RPM_CAP=2600;
    private int index=0,saved=0;private boolean armed=false,advance=false;
    private String status="Ready",file="None";
    @Override public void runOpMode(){
        waitForStart();boolean r0=gamepad1.right_bumper,a=gamepad1.a,b=gamepad1.b,x=gamepad1.x,y=gamepad1.y;
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r){
                if(gamepad1.a&&!a){index=(index+1)%DUTY.length;armed=false;advance=false;}
                if(gamepad1.b&&!b){index=Math.floorMod(index-1,DUTY.length);armed=false;advance=false;}
                if(gamepad1.x&&!x&&advance){index=Math.min(index+1,DUTY.length-1);armed=false;advance=false;}
                if(gamepad1.y&&!y)armed=!armed;
            }
            if(r&&!r0&&armed&&!gamepad1.back){armed=false;advance=false;trial();}
            r0=gamepad1.right_bumper;a=gamepad1.a;b=gamepad1.b;x=gamepad1.x;y=gamepad1.y;
            telemetry.addLine("UNLOADED ONLY. Secure shooter, stay clear, wait for complete stop.");
            telemetry.addLine("V8.1 EXTENDED: 10 sec drive + 5 sec coast");telemetry.addData("Preset", "%d/%d | %.0f%% duty",index+1,DUTY.length,100*DUTY[index]);
            telemetry.addData("Unloaded confirmed",armed);telemetry.addData("45% completed / peak", "%d / %.0f RPM", completed45,peak45);telemetry.addLine("50% only after two successful 45% runs below 2250 RPM. Guard trip locks tests.");telemetry.addLine("Y confirm | hold RB run | X next | A/B choose | BACK abort");
            telemetry.addData("Result",status);telemetry.addData("CSV",file);telemetry.addData("Saved",saved);telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private double rpm(DcMotorEx m){return m.getVelocity()*60/AdvancedSettings.WHEEL_TICKS_PER_REV;}
    private static double volts(VoltageSensor s){return s.getVoltage();}
    private void trial(){
        DcMotorEx m=null; DcMotor.RunMode oldMode=null; DcMotor.ZeroPowerBehavior oldZero=null; DcMotorSimple.Direction oldDir=null;
        BufferedWriter out=null;status="Running";file="None";long t0=System.nanoTime();
        double peakRpm=0;
        if(guardLocked){status="Locked: guard tripped; STOP and inspect data";return;}
        if(DUTY[index]>.45&&(completed45<2||peak45>=2250)){status="50% blocked: need two safe 45% runs below 2250 RPM";return;}
        try{
            if(!held())return;
            DcMotorEx candidate=hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());
            for(String name:new String[]{"frontLeft","backLeft","frontRight","backRight"}){DcMotorEx d=hardwareMap.tryGet(DcMotorEx.class,name);if(d!=null&&d.getController()==candidate.getController()&&d.getPortNumber()==candidate.getPortNumber())throw new IllegalStateException("Flywheel aliases drive motor");}
            if(!(AdvancedSettings.WHEEL_TICKS_PER_REV>0)||!Double.isFinite(AdvancedSettings.WHEEL_TICKS_PER_REV))throw new IllegalStateException("Invalid encoder scale");
            VoltageSensor battery=hardwareMap.voltageSensor.iterator().next();
            double v0=volts(battery);if(!Double.isFinite(v0)||v0<11.5||v0>16)throw new IllegalStateException("Battery must be 11.5–16 V before test");
            if(!Double.isFinite(rpm(candidate))||Math.abs(rpm(candidate))>50)throw new IllegalStateException("Wait for wheel to stop");
            m=candidate;oldMode=m.getMode();oldZero=m.getZeroPowerBehavior();oldDir=m.getDirection();
            m.setPower(0);m.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);m.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
            File f=File.createTempFile("FlywheelID-",".csv",dir);file=f.getName();out=new BufferedWriter(new FileWriter(f));
            out.write("preset,duty_target,event,t_s,duty_applied,rpm,volts,amps,status\n");out.flush();
            double applied=0,overSince=Double.NaN; t0=System.nanoTime();
            while(true){
                double t=(System.nanoTime()-t0)*1e-9, speed=rpm(m),v=volts(battery),amp=m.getCurrent(CurrentUnit.AMPS);
                if(Double.isFinite(speed))peakRpm=Math.max(peakRpm,speed);
                if(!held())status="Abort: release/STOP";
                else if(!Double.isFinite(v)||v<MIN_V||v>16)status="Abort: voltage";
                else if(!Double.isFinite(speed)||speed< -100||Math.abs(speed)>=Math.min(RPM_CAP,AdvancedSettings.MAX_WHEEL_RPM))status="Abort: RPM guard";
                else if(!Double.isFinite(amp)||amp>=9)status="Abort: current guard";
                else if(t>=TOTAL)status="Duration reached";
                if(amp>=7.5){if(Double.isNaN(overSince))overSince=t;else if(t-overSince>=.25)status="Abort: sustained current";}else overSince=Double.NaN;
                boolean end=!status.equals("Running");
                // Safety cut before disk IO. Recorded duty is the input preceding this sample.
                if(end||t>=DRIVE_SECONDS)m.setPower(0);
                out.write(String.format(Locale.US,"%d,%.3f,%s,%.6f,%.4f,%.3f,%.3f,%.3f,\"%s\"%n",index+1,DUTY[index],end?"final":t<DRIVE_SECONDS?"drive":"coast",t,applied,speed,v,amp,status));out.flush();
                if(end){advance=status.equals("Duration reached");
                    if(advance&&DUTY[index]==.45){completed45++;peak45=Math.max(peak45,peakRpm);}
                    if(status.contains("guard")||status.contains("voltage")||status.contains("sustained current"))guardLocked=true;
                    break;}
                applied=t<DRIVE_SECONDS?Math.min(DUTY[index],RAMP*t):0;
                if(!held()){m.setPower(0);status="Abort: release/STOP";break;}
                m.setPower(applied);
                telemetry.addData("Duty / RPM","%.0f%% / %.0f",100*applied,speed);telemetry.addData("Voltage / current","%.2f V / %.2f A",v,amp);telemetry.addLine("Release RB/BACK to stop. Wheel coasts after power cut.");telemetry.update();sleep(35);
            }
        }catch(Exception e){status="Abort: "+e.getMessage();advance=false;guardLocked=true;}
        finally{
            if(m!=null){try{m.setPower(0);}catch(RuntimeException e){status+="; stop failed";}
                // No velocity setpoint or PIDF modifications. Restore previous mode at zero power.
                try{if(oldMode!=null&&oldMode!=DcMotor.RunMode.STOP_AND_RESET_ENCODER)m.setMode(oldMode);if(oldDir!=null)m.setDirection(oldDir);if(oldZero!=null)m.setZeroPowerBehavior(oldZero);m.setPower(0);}catch(RuntimeException e){status+="; restore failed";advance=false;}}
            if(out!=null)try{out.close();saved++;}catch(IOException e){status+="; CSV close failed";advance=false;}
        }
    }
}
