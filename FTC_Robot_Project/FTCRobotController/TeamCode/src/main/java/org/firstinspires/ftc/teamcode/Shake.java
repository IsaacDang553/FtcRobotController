package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerImpl;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManagerNotifier;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.util.concurrent.Executors;
import java.util.concurrent.ScheduledExecutorService;
import java.util.concurrent.TimeUnit;
import java.util.concurrent.atomic.AtomicReference;

/** Short Blocks name for bounded chassis agitation at the shooting position. */
@SuppressWarnings("unused")
public final class Shake extends BlocksOpModeCompanion {
    private static final AtomicReference<Session> ACTIVE=new AtomicReference<>();
    private static final AtomicReference<Session> LAST=new AtomicReference<>();
    private static volatile LinearOpMode failureOwner;
    private static volatile String failureMessage="";
    private Shake(){}

    @ExportToBlocks(tooltip="Shake near the current position, hold heading, then recenter. Waits until finished.",
            comment="0 degrees = forward/back; 90 = left/right. Start with 0.20 power, 0.30 inch sway and 1 cycle. Flywheel and servo monitoring continue.",
            parameterLabels={"Axis (degrees)","Power (>0 to 0.35)","Sway each side (inches)","Cycles (1 to 6)"})
    public static void run(double degrees,double power,double swayInches,int cycles) {
        Job job=begin(degrees,power,swayInches,cycles);if(job==null)return;
        Session s=job.session;ShakeMotion token=job.motion;
        try {while(s.owner.opModeIsActive()&&!Thread.currentThread().isInterrupted()&&s.active(token))s.owner.sleep(10);}
        finally {s.finish(token);}
    }
    @ExportToBlocks(tooltip="Start the same bounded shake and continue to the next block immediately.",
            comment="Use before a waiting feed pulse to shake and feed together. This owns the drivetrain until finished/stopped; do not run another drive controller at the same time.",
            parameterLabels={"Axis (degrees)","Power (>0 to 0.35)","Sway each side (inches)","Cycles (1 to 6)"})
    public static void start(double degrees,double power,double swayInches,int cycles) {
        begin(degrees,power,swayInches,cycles);
    }
    @ExportToBlocks(tooltip="Start a bounded timed shake and continue immediately. Total budget includes preparation and final recentering.",
            comment="Use 3 seconds for the final shooting window. The last 0.8 seconds are reserved for recentering. Ends early if recentered or a guard stops it.",
            parameterLabels={"Axis (degrees)","Power (>0 to 0.35)","Sway each side (inches)","Total budget (seconds, 1 to 3)"})
    public static void startTimed(double degrees,double power,double swayInches,double seconds) {
        if(!Double.isFinite(seconds)||seconds<1||seconds>3){
            stop();failureOwner=linearOpMode;failureMessage="Timed shake budget must be from 1 to 3 seconds";return;
        }
        begin(degrees,power,swayInches,1,seconds);
    }
    @ExportToBlocks(tooltip="Stop shaking and cut drivetrain power now. An interrupted shake does not recenter.")
    public static void stop(){stopFor(linearOpMode);}
    static void stopFor(LinearOpMode owner){Session s=ACTIVE.get();if(s!=null&&s.owner==owner)s.close();}
    @ExportToBlocks(tooltip="Boolean: the shake or its final recenter is still running. Use in IF/WHILE.")
    public static boolean active(){Session s=readSession();return s!=null&&s.active(s.task());}
    @ExportToBlocks(tooltip="Boolean: the last shake completed its cycles and settled near its starting pose.")
    public static boolean ok(){Session s=readSession();return !hasFailure()&&s!=null&&s.ok();}
    @ExportToBlocks(tooltip="Text: shake progress, completion or reason it stopped. Connect to telemetry.")
    public static String status(){Session s=readSession();return hasFailure()?failureMessage:s==null?"No shake command":s.status();}

    private static synchronized Job begin(double degrees,double power,double sway,int cycles) {
        return begin(degrees,power,sway,cycles,Double.NaN);
    }
    private static synchronized Job begin(double degrees,double power,double sway,int cycles,double budgetSeconds) {
        double requestedAt=seconds();
        LinearOpMode owner=linearOpMode;
        if(owner==null||!owner.opModeIsActive())return null;
        // Shake currently constructs its own drive and localizer. Do not let it
        // reinitialize the IMU or take over motors in an initialized field session.
        if(FieldOdometry.isInitialized(owner)){
            failureOwner=owner;failureMessage="Shake unavailable in V6 field mode; use shared odometry moves.";
            owner.telemetry.addData("Shake",failureMessage);owner.telemetry.update();return null;
        }
        String error=ShakeMotion.inputError(degrees,power,sway,cycles);
        if(!error.isEmpty()){stop();failureOwner=owner;failureMessage=error;return null;}
        failureMessage="";failureOwner=owner;
        Session s=ACTIVE.get();
        if(s==null||s.owner!=owner||s.closed){
            AppUtil app=AppUtil.getInstance();
            OpModeManagerImpl manager=OpModeManagerImpl.getOpModeManagerOfActivity(app.getRootActivity());
            if(manager==null)manager=OpModeManagerImpl.getOpModeManagerOfActivity(app.getActivity());
            if(manager==null||manager.getActiveOpMode()!=owner){failureMessage="Waiting for active Blocks OpMode";return null;}
            if(s!=null)s.close();
            try{s=new Session(owner,new RobotDrive(owner));}
            catch(RuntimeException e){failureMessage="Shake drive unavailable: "+e.getMessage();return null;}
            ACTIVE.set(s);LAST.set(s);
            if(manager.registerListener(s)!=owner||owner.isStopRequested()){s.close();return null;}
            s.startMonitor();
        }
        ShakeMotion motion=s.begin(degrees,power,sway,cycles,
                Double.isNaN(budgetSeconds)?Double.NaN:requestedAt+budgetSeconds);
        return motion==null?null:new Job(s,motion);
    }
    private static boolean hasFailure(){return failureOwner==linearOpMode&&!failureMessage.isEmpty();}
    private static Session readSession(){Session s=ACTIVE.get();if(s!=null&&s.owner==linearOpMode)return s;s=LAST.get();return s!=null&&s.owner==linearOpMode?s:null;}
    private static double seconds(){return System.nanoTime()*1e-9;}

    private static final class Job {
        final Session session;final ShakeMotion motion;
        Job(Session session,ShakeMotion motion){this.session=session;this.motion=motion;}
    }

    interface Drive {
        default void prepare(){}
        Pose2d sample();
        PoseVelocity2d velocity();
        void command(PoseVelocity2d power);
        void stop();
        default void release(){stop();}
    }
    private static final class RobotDrive implements Drive {
        private final LinearOpMode owner;
        private MecanumDrive drive;
        private MotorState[] saved;
        private PoseVelocity2d velocity=new PoseVelocity2d(new Vector2d(0,0),0);
        RobotDrive(LinearOpMode owner){this.owner=owner;}
        public void prepare(){
            release();
            // Capture native Blocks settings before the team's drive constructor changes them.
            String[] names={"frontRight","backRight","frontLeft","backLeft"};
            MotorState[] states=new MotorState[names.length];
            for(int i=0;i<names.length;i++)states[i]=new MotorState(owner.hardwareMap.get(DcMotorEx.class,names[i]));
            saved=states;
            try{drive=new MecanumDrive(owner.hardwareMap,new Pose2d(0,0,0),true);}
            catch(RuntimeException failure){
                try{release();}catch(RuntimeException restoreFailure){failure.addSuppressed(restoreFailure);}
                throw failure;
            }
        }
        public Pose2d sample(){velocity=drive.localizer.update();return drive.localizer.getPose();}
        public PoseVelocity2d velocity(){return velocity;}
        public void command(PoseVelocity2d power){drive.setDrivePowers(power);}
        public void stop(){
            RuntimeException failure=null;
            if(saved!=null)for(MotorState state:saved){
                try{state.motor.setPower(0);}catch(RuntimeException e){failure=e;}
            }
            if(failure!=null)throw failure;
        }
        public void release(){
            if(saved==null)return;
            RuntimeException failure=null;
            try{
                // Zero every wheel before restoring any direction or run mode.
                try{stop();}catch(RuntimeException e){failure=e;}
                for(MotorState state:saved){
                    try{state.restore();}catch(RuntimeException e){failure=e;}
                }
            }finally{saved=null;drive=null;}
            if(failure!=null)throw failure;
        }
    }
    static final class MotorState {
        final DcMotorEx motor;
        private final DcMotorSimple.Direction direction;
        private final DcMotor.RunMode mode;
        private final DcMotor.ZeroPowerBehavior zeroPower;
        MotorState(DcMotorEx motor){
            this.motor=motor;direction=motor.getDirection();mode=motor.getMode();zeroPower=motor.getZeroPowerBehavior();
            if(mode==DcMotor.RunMode.STOP_AND_RESET_ENCODER)
                throw new IllegalStateException("Finish drive encoder reset before shaking");
        }
        void restore(){
            RuntimeException failure=null;
            try{motor.setPower(0);}catch(RuntimeException e){failure=e;}
            try{motor.setDirection(direction);}catch(RuntimeException e){failure=e;}
            try{motor.setMode(mode);}catch(RuntimeException e){failure=e;}
            try{motor.setZeroPowerBehavior(zeroPower);}catch(RuntimeException e){failure=e;}
            if(failure!=null)throw failure;
        }
    }
    private static final class Session implements OpModeManagerNotifier.Notifications {
        final LinearOpMode owner;
        private final Drive drive;
        private ShakeMotion motion;
        private String error="";
        private final ScheduledExecutorService monitor=Executors.newSingleThreadScheduledExecutor(task->{
            Thread t=new Thread(task,"FTC bounded shake");t.setDaemon(true);return t;
        });
        volatile boolean closed;
        Session(LinearOpMode owner,Drive drive){this.owner=owner;this.drive=drive;}
        synchronized void startMonitor(){if(!closed)monitor.scheduleWithFixedDelay(this::poll,0,10,TimeUnit.MILLISECONDS);}
        private boolean usable(){return !closed&&owner.isStarted()&&!owner.isStopRequested();}
        synchronized ShakeMotion begin(double degrees,double power,double sway,int cycles,double deadline){
            if(!usable())return null;
            try{
                if(motion!=null)motion.stop("Replaced by new shake");
                drive.release();
                drive.prepare();
                Pose2d origin=drive.sample();
                double now=seconds();
                if(!Double.isNaN(deadline)&&now>=deadline){
                    error="Shake skipped: time budget elapsed during setup";drive.release();return null;
                }
                motion=Double.isNaN(deadline)?new ShakeMotion(origin,degrees,power,sway,cycles,now)
                        :ShakeMotion.timed(origin,degrees,power,sway,now,deadline);
                error="";poll();
                return usable()&&motion.active()?motion:null;
            }catch(RuntimeException e){hardwareFailure(e);return null;}
        }
        synchronized ShakeMotion task(){return motion;}
        synchronized boolean active(ShakeMotion expected){
            if(!usable()||expected==null||motion!=expected||!motion.active())return false;
            poll();return usable()&&motion==expected&&motion.active();
        }
        synchronized void finish(ShakeMotion expected){if(!closed&&expected!=null&&motion==expected&&motion.active())close();}
        synchronized boolean ok(){return motion!=null&&motion.ok()&&error.isEmpty();}
        synchronized String status(){return error.isEmpty()?motion==null?"No shake command":motion.status():error;}
        private synchronized void poll(){
            if(!usable()){close();return;}
            if(motion==null||!motion.active())return;
            try{
                Pose2d pose=drive.sample();
                PoseVelocity2d power=motion.update(pose,drive.velocity(),seconds());
                if(motion.active())drive.command(power);else drive.release();
            }catch(RuntimeException e){hardwareFailure(e);}
        }
        private void hardwareFailure(RuntimeException e){error="Shake stopped: drive/odometry error";RobotLog.ee("Shake",e,error);close();}
        synchronized void close(){
            if(closed)return;closed=true;
            if(motion!=null)motion.stop("Shake stopped");
            try{drive.release();}catch(RuntimeException e){error="Shake stop/restore failed";RobotLog.ee("Shake",e,error);}
            finally{monitor.shutdown();ACTIVE.compareAndSet(this,null);}
        }
        public void onOpModePreInit(OpMode next){close();}
        public void onOpModePreStart(OpMode starting){}
        public void onOpModePostStop(OpMode stopped){if(stopped==owner)close();}
    }
}
