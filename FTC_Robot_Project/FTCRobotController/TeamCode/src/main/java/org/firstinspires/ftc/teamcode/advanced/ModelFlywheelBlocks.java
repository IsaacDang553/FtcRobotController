package org.firstinspires.ftc.teamcode.advanced;

import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/** Opt-in experimental Blocks. Do not mix with RPM/FlywheelBlocks/Transfer or another motor writer. */
public final class ModelFlywheelBlocks extends BlocksOpModeCompanion {
    private static ModelFlywheelSession session;
    private static String message="Not started";
    private ModelFlywheelBlocks(){}
    @ExportToBlocks(tooltip="UNLOADED experimental 2250 RPM hold. Confirm clear guarded assembly. Maximum 20.5 seconds. Never mix legacy shooter or feeder Blocks.",parameterLabels={"Duration (seconds)","Tolerance (RPM)","Confirmed unloaded"})
    public static synchronized boolean startModelFlywheel(double duration,double tolerance,boolean unloaded){
        LinearOpMode o=linearOpMode;
        if(o==null||!o.opModeIsActive()||!unloaded||!ModelFlywheelSession.validDuration(duration)||!Double.isFinite(tolerance)||tolerance<30||tolerance>60){stopModelFlywheel();message="Invalid start or unloaded confirmation";return false;}
        if(session!=null&&session.running()){message="Already running; stop first";return false;}
        try{session=new ModelFlywheelSession(o,duration,tolerance,()->o.opModeIsActive()&&!o.gamepad1.back);message="Running";return true;}
        catch(Exception e){message="Start failed: "+e.getMessage();return false;}
    }
    public static synchronized ModelFlywheelSession current(){return session!=null&&session.owns(linearOpMode)?session:null;}
    @ExportToBlocks(tooltip="True only for fresh measured RPM readiness. No feeder action.")
    public static boolean modelFlywheelReady(){ModelFlywheelSession s=current();return s!=null&&s.ready();}
    @ExportToBlocks(tooltip="Wait for measured readiness; stops hold on timeout.",parameterLabels={"Timeout (seconds)"})
    public static boolean waitModelFlywheel(double timeout){
        ModelFlywheelSession s=current();LinearOpMode o=linearOpMode;
        if(s==null||o==null||!Double.isFinite(timeout)||timeout<=0||timeout>20.5){stopModelFlywheel();return false;}
        long begin=System.nanoTime();while(o.opModeIsActive()&&s.running()&&(System.nanoTime()-begin)*1e-9<timeout){if(s.ready())return true;o.sleep(20);}
        if(s.ready())return true;s.close();return false;
    }
    @ExportToBlocks(tooltip="Read filtered motor-shaft RPM; NaN without a session.")
    public static double modelFlywheelRPM(){ModelFlywheelSession s=current();return s==null?Double.NaN:s.rpm();}
    @ExportToBlocks(tooltip="True while experimental session is running.")
    public static boolean modelFlywheelRunning(){ModelFlywheelSession s=current();return s!=null&&s.running();}
    @ExportToBlocks(tooltip="Read diagnostic status.")
    public static String modelFlywheelStatus(){ModelFlywheelSession s=current();return s==null?message:s.status();}
    @ExportToBlocks(tooltip="Stop experimental flywheel and restore motor settings.")
    public static synchronized void stopModelFlywheel(){ModelFlywheelSession s=current();if(s!=null)s.close();}
}
