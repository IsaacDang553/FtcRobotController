package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.ReadyShotRoutine;

/** Opt-in replacement for the shooting stage, not for the original RPM/Transfer Blocks. */
public final class ReadyShotAutoBlocks extends BlocksOpModeCompanion {
    private ReadyShotAutoBlocks(){}
    @ExportToBlocks(tooltip="Experimental loaded shooting stage. Starts each calibrated pulse only after RPM settles; stops before park. Never mix with legacy RPM/Transfer or other motor writers.",parameterLabels={"Seconds since START","Calibrated one-ball pulse (ms)","Tolerance RPM","Max feed attempts"},parameterDefaultValues={"0","0","60","1"})
    public static boolean shootReadyUntilPark(double elapsed,double pulseMs,double tolerance,double maxAttempts){
        if(linearOpMode==null||!Double.isFinite(maxAttempts)||maxAttempts!=Math.rint(maxAttempts)||maxAttempts<1||maxAttempts>3)return false;
        ReadyShotRoutine.Result r=ReadyShotRoutine.run(linearOpMode,elapsed,pulseMs,tolerance,(int)maxAttempts);
        linearOpMode.telemetry.addData("Shot stage",r.status);linearOpMode.telemetry.addData("Feed pulses completed",r.completed);linearOpMode.telemetry.update();return r.ok;
    }
}
