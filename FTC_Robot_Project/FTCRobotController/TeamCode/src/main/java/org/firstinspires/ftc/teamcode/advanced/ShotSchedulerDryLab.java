package org.firstinspires.ftc.teamcode.advanced;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;
/** No hardware access whatsoever. Simulated readiness / timeouts only. */
@TeleOp(name="V9.5 - Virtual Shot Scheduler",group="Diagnostics")
public final class ShotSchedulerDryLab extends LinearOpMode {
    @Override public void runOpMode(){waitForStart();boolean old=gamepad1.a;String status="A: run virtual tests (no motor commands)";
        while(opModeIsActive()){
            if(gamepad1.a&&!old){try{File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory");File f=File.createTempFile("FlywheelLab-VirtualShot95-",".csv",dir);try(BufferedWriter w=new BufferedWriter(new FileWriter(f))){w.write("scenario,t_s,simulated_ready,state,virtual_shots\n");for(int k=0;k<3;k++){ShotDryRunPlanner p=new ShotDryRunPlanner(3,.25,10);for(int i=0;i<=100&&opModeIsActive();i++){double t=i*.1;boolean ready=k==0?(i>=10&&i<15||i>=35&&i<40||i>=60):k==1?false:i>=10;ShotDryRunPlanner.State s=p.step(t,ready,k!=2||i<13);w.write(String.format(Locale.US,"%d,%.1f,%b,%s,%d%n",k,t,ready,s,p.virtualCompleted()));if(s==ShotDryRunPlanner.State.COMPLETE||s==ShotDryRunPlanner.State.ABORT)break;}}}status="Saved "+f.getName();}catch(Exception e){status="Error: "+e.getMessage();}}
            old=gamepad1.a;telemetry.addLine(status);telemetry.addLine("Entirely simulated; no physical shot or motor command.");telemetry.update();sleep(50);
        }
    }
}
