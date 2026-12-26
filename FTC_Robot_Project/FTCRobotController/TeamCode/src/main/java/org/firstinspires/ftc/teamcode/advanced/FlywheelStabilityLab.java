package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.Iterator;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** V7 diagnostic only. No feeder or drivetrain commands. Every run requires Y + fresh RB. */
@TeleOp(name="V7 - Flywheel Stability Lab", group="Diagnostics")
public final class FlywheelStabilityLab extends LinearOpMode {
    private static final String[] MODES={"NATIVE_STEP","NATIVE_RAMP","TRIM_NO_ASSIST"};
    private static final double TARGET=2250, SECONDS=6.5;
    private int mode, count;
    private boolean armed;
    private String last="No trial", file="None";
    @Override public void runOpMode() {
        waitForStart();
        boolean a=gamepad1.a,y=gamepad1.y,rb=gamepad1.right_bumper;
        while(opModeIsActive()) {
            boolean ar=gamepad1.a,yr=gamepad1.y,br=gamepad1.right_bumper;
            if(!br){
                if(ar&&!a){mode=(mode+1)%MODES.length;armed=false;}
                if(yr&&!y)armed=!armed;
            }
            if(br&&!rb&&armed&&!gamepad1.back){armed=false;runTrial();}
            a=gamepad1.a;y=gamepad1.y;rb=gamepad1.right_bumper;
            telemetry.addLine("REMOVE ALL BALLS. Secure shooter; keep clear until wheel stops.");
            telemetry.addData("Profile",MODES[mode]);telemetry.addData("Confirmed unloaded",armed);
            telemetry.addLine("A profile | Y confirm | hold RB run | release RB or BACK stop");
            telemetry.addData("Last result",last);telemetry.addData("CSV",file);telemetry.addData("Saved trials",count);telemetry.update();sleep(50);
        }
    }
    private boolean held(){return opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back;}
    private void runTrial(){
        FlywheelShooter shooter=null; BufferedWriter out=null; long t0=System.nanoTime();
        double peak=0,readyAt=Double.NaN;String status="Duration reached";
        try{
            if(!held())return;
            File dir=AppUtil.ROBOT_DATA_DIR;
            if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
            File f=File.createTempFile("FlywheelLab-",".csv",dir);file=f.getName();
            out=new BufferedWriter(new FileWriter(f));
            out.write("profile,event,t_s,target_rpm,command_rpm,actual_rpm,volts,amps,ready,status\n");out.flush();
            Iterator<VoltageSensor> sensors=hardwareMap.voltageSensor.iterator();
            double initialVoltage=sensors.hasNext()?sensors.next().getVoltage():Double.NaN;
            if(!Double.isFinite(initialVoltage)||initialVoltage<10.5||initialVoltage>16)
                throw new IllegalStateException("Invalid/low battery before spin-up");
            shooter=FlywheelShooter.open(hardwareMap,false);
            shooter.setRampRate(mode==1?1500:0);
            shooter.setOverspeedCoasting(false);shooter.setRecoveryAssist(false);
            shooter.setSpinupAssist(false);shooter.setFastResponse(false);
            shooter.setVelocityTrimEnabled(mode==2);
            if(!shooter.validRpm(TARGET))throw new IllegalStateException("Invalid/unavailable shooter");
            t0=System.nanoTime();
            while(held()){
                double t=(System.nanoTime()-t0)*1e-9;
                if(t>=SECONDS)break;
                shooter.update(System.nanoTime()*1e-9,TARGET,false,false);
                double rpm=shooter.actualRpm(), v=shooter.batteryVolts(), amps=shooter.currentAmps();
                peak=Math.max(peak,rpm);
                if(shooter.rpmReady()&&Double.isNaN(readyAt))readyAt=t;
                write(out,"sample",t,shooter,shooter.status());
                if(shooter.faulted()){status="Fault: "+shooter.status();break;}
                if(!Double.isFinite(v)||v<10.5||v>16){status="Abort: voltage";break;}
                if(!Double.isFinite(rpm)||Math.abs(rpm)>3000){status="Abort: RPM limit";break;}
                telemetry.addData("Profile",MODES[mode]);telemetry.addData("RPM actual / commanded","%.0f / %.0f",rpm,shooter.commandRpm());
                telemetry.addData("Voltage / amps","%.2f / %.2f",v,amps);telemetry.addData("Ready",shooter.rpmReady());
                telemetry.addLine("Release RB to stop.");telemetry.update();sleep(40);
            }
            if(!held())status="Operator release/STOP";
        }catch(Exception e){status="Abort: "+e.getMessage();}
        finally{
            // Cut motor before final disk IO, even on interruption or logger failure.
            if(shooter!=null)try{shooter.stop();}catch(RuntimeException e){status+="; stop error";}
            if(out!=null)try{
                out.write(String.format(Locale.US,"%s,final,%.6f,%.0f,0,,,,false,\"%s\"%n",MODES[mode],(System.nanoTime()-t0)*1e-9,TARGET,status.replace("\"","\"\"")));
                out.close();count++;
            }catch(IOException e){status+="; CSV write failed";try{out.close();}catch(IOException ignored){}}
            last=String.format(Locale.US,"%s | peak %.0f | first ready %.2fs",status,peak,readyAt);
        }
    }
    private void write(BufferedWriter out,String event,double t,FlywheelShooter s,String status)throws IOException{
        out.write(String.format(Locale.US,"%s,%s,%.6f,%.0f,%.3f,%.3f,%.3f,%.3f,%s,\"%s\"%n",MODES[mode],event,t,TARGET,s.commandRpm(),s.actualRpm(),s.batteryVolts(),s.currentAmps(),s.rpmReady(),status.replace("\"","\"\"")));
        out.flush();
    }
}
