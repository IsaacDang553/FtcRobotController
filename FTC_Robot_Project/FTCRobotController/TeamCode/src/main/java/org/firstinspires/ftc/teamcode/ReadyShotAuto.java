package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.teamcode.advanced.ReadyShotRoutine;

/** Stationary test autonomous. No automatic intake, movement, or parking. */
@Autonomous(name="V10.2 - Ready Shot Auto",group="Experimental")
public final class ReadyShotAuto extends LinearOpMode {
    // Set ONLY to a previously measured one-ball duration, in milliseconds. Zero disables.
    private static final int CALIBRATED_PULSE_MS=0;
    @Override public void runOpMode(){
        int pulse=CALIBRATED_PULSE_MS,attempts=1;boolean confirmed=false,u=false,d=false,l=false,r=false,y=false;
        while(!isStarted()&&!isStopRequested()){
            if(gamepad1.dpad_up&&!u){pulse=Math.min(1000,pulse+10);confirmed=false;}
            if(gamepad1.dpad_down&&!d){pulse=Math.max(0,pulse-10);confirmed=false;}
            if(gamepad1.dpad_right&&!r){attempts=Math.min(3,attempts+1);confirmed=false;}
            if(gamepad1.dpad_left&&!l){attempts=Math.max(1,attempts-1);confirmed=false;}
            if(gamepad1.y&&!y&&pulse>0)confirmed=true;
            if(gamepad1.back)confirmed=false;
            u=gamepad1.dpad_up;d=gamepad1.dpad_down;l=gamepad1.dpad_left;r=gamepad1.dpad_right;y=gamepad1.y;
            telemetry.addLine("Stationary experimental shooter. Clear approved target/backstop; verify hardware.");
            telemetry.addLine("UP/DOWN: calibrated ms (10 ms step); LEFT/RIGHT: attempts; Y confirm setup.");
            telemetry.addData("Pulse ms / attempts",pulse+" / "+attempts);telemetry.addData("Armed",confirmed);telemetry.addLine("START only after confirming calibrated pulse; BACK/STOP aborts.");telemetry.update();sleep(50);
        }
        if(isStopRequested()||!confirmed||pulse<=0)return;
        ReadyShotRoutine.Result result=ReadyShotRoutine.run(this,0,pulse,60,attempts);
        telemetry.addData("Result",result.status);telemetry.addData("Completed pulses (not confirmed balls)",result.completed);telemetry.update();
        while(opModeIsActive())sleep(100);
    }
}
