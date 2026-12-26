package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.ModelFlywheelBlocks;
import org.firstinspires.ftc.teamcode.advanced.ModelFlywheelSession;
import java.util.function.BooleanSupplier;

/** Experimental integration only: bounded forward travel with the existing V7 localizer and live model session. */
public final class ModelDriveBlocks extends BlocksOpModeCompanion {
    private ModelDriveBlocks(){}
    @ExportToBlocks(tooltip="Experimental unloaded concurrent test, only after V9.2/V9.3 and stationary session pass. Forward up to 12 inches, 20% power max. Stops both on failure.",parameterLabels={"Forward inches"})
    public static boolean driveForwardWithModel(double inches){
        return runFor(linearOpMode,ModelFlywheelBlocks.current(),inches,()->true);
    }
    static boolean runFor(LinearOpMode o,ModelFlywheelSession s,double inches,BooleanSupplier permission){
        if(o==null||!o.opModeIsActive()||s==null||!s.owns(o)||!s.running()||!permission.getAsBoolean()||!Double.isFinite(inches)||inches<=0||inches>12){if(s!=null)s.close();return false;}
        try{
            if(!FieldOdometry.isInitialized(o))throw new IllegalStateException("Initialize field odometry first");MecanumDrive drive=FieldOdometry.forRelative(o);Pose2d p=FieldOdometry.sample(o);double h=p.heading.toDouble(),x=Math.cos(h),y=Math.sin(h);
            OdometryMotion.Move move=OdometryMotion.Move.drive("Model concurrent forward",p.position.x+inches*x,p.position.y+inches*y,Math.toDegrees(h),x,y,true,.20);
            long begin=System.nanoTime();
            OdometryMotion.Result r=new OdometryMotion(o,drive,true).run(move,()->!o.opModeIsActive()||o.gamepad1.back||!permission.getAsBoolean()||!s.running()||(System.nanoTime()-begin)*1e-9>=6,reading->{o.telemetry.addData("Drive",reading.status);o.telemetry.addData("Model RPM",s.rpm());o.telemetry.update();});
            if(!r.complete||!s.running()){FieldOdometry.invalidate(o);s.close();return false;}
            return true;
        }catch(RuntimeException e){FieldOdometry.invalidate(o);s.close();o.telemetry.addData("Model drive failure",e.getMessage());o.telemetry.update();return false;}
    }
}
