package org.firstinspires.ftc.teamcode.advanced;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;

/** Exercises the actual new Blocks session backend, not the legacy shooter. No drive or transfer writes. */
@TeleOp(name="V9.4 - Model Session Lab",group="Diagnostics")
public final class ModelSessionLab extends LinearOpMode {
    @Override public void runOpMode(){
        waitForStart();boolean y=gamepad1.y,rb=gamepad1.right_bumper,armed=false,locked=false;int done=0;String result="Ready";
        while(opModeIsActive()){
            boolean r=gamepad1.right_bumper;
            if(!r&&gamepad1.y&&!y&&!locked&&done<2)armed=true;
            if(gamepad1.back)armed=false;
            if(r&&!rb&&armed&&!locked&&done<2){armed=false;
                try(ModelFlywheelSession s=new ModelFlywheelSession(this,12,60,()->opModeIsActive()&&gamepad1.right_bumper&&!gamepad1.back)){
                    boolean readySeen=false;double readySince=Double.NaN;boolean verified=false;
                    while(opModeIsActive()&&s.running()){
                        // Emulates Blocks doing other synchronous work while the service regulates in background.
                        if(s.ready()){readySeen=true;if(Double.isNaN(readySince))readySince=s.elapsed();if(s.elapsed()-readySince>=.5)verified=true;}else readySince=Double.NaN;
                        telemetry.addData("RPM / ready","%.1f / %b",s.rpm(),s.ready());telemetry.addData("Elapsed","%.2f / 12",s.elapsed());telemetry.addData("Trial",done+1);telemetry.update();sleep(100);
                    }
                    result=s.status();if(readySeen&&verified&&result.equals("Duration reached")){done++;}else locked=true;
                }catch(Exception e){result="Start failed: "+e.getMessage();locked=true;}
            }
            rb=gamepad1.right_bumper;y=gamepad1.y;
            telemetry.addLine("UNLOADED; Y then hold RB 12 s; release/BACK stop");telemetry.addData("Completed",done+"/2");telemetry.addData("Armed / locked",armed+" / "+locked);telemetry.addData("Result",result);telemetry.addLine("Wait for full coast and cooldown; export if locked.");telemetry.update();sleep(50);
        }
    }
}
