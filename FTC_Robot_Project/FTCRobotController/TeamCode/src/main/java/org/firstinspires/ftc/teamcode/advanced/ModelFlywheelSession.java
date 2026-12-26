package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.*;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;
import java.util.concurrent.*;
import java.util.function.BooleanSupplier;

/** Experimental bounded session; never commands transfer or drivetrain. */
public final class ModelFlywheelSession implements OpModeManagerNotifier.Notifications, AutoCloseable {
    private final LinearOpMode owner;
    private final BooleanSupplier permission;
    private final OpModeManagerImpl manager;
    private final DcMotorEx motor,transfer;
    private final DcMotorEx[] wheels;
    private final VoltageSensor battery;
    private final DcMotor.RunMode oldMode;
    private final DcMotor.ZeroPowerBehavior oldZero;
    private final DcMotorSimple.Direction oldDir;
    private final AdaptiveFeedforwardPI pi=new AdaptiveFeedforwardPI(.03231);
    private final EncoderSlopeEstimate estimator=new EncoderSlopeEstimate();
    private final ScheduledExecutorService worker=Executors.newSingleThreadScheduledExecutor(r->{Thread t=new Thread(r,"Experimental model flywheel");t.setDaemon(true);return t;});
    private final double duration;
    private BufferedWriter csv;
    private String csvName="";
    private final double[] wheelAmps=new double[4];
    private final double[] wheelDuty=new double[4];
    private double start,last,raw,filtered,applied,volts,amps,driveAmps,stableSince=Double.NaN,overSince=Double.NaN;
    private double regression=Double.NaN, firstReady=Double.NaN;
    private boolean closed,ready;
    private String status="Starting";
    private static double now(){return System.nanoTime()*1e-9;}
    private static boolean same(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    static boolean readyBand(double raw,double filtered,double tolerance){return Double.isFinite(raw)&&Double.isFinite(filtered)&&Math.abs(raw-2250)<=100&&Math.abs(filtered-2250)<=tolerance;}
    static boolean validDuration(double d){return Double.isFinite(d)&&d>0&&d<=20.5;}
    private final double tolerance;
    public ModelFlywheelSession(LinearOpMode owner,double duration,double tolerance,BooleanSupplier permission) throws IOException {
        if(owner==null||!owner.opModeIsActive()||!validDuration(duration)||!Double.isFinite(tolerance)||tolerance<30||tolerance>60||permission==null||!permission.getAsBoolean())throw new IllegalArgumentException("Invalid active session or parameters");
        this.owner=owner;this.duration=duration;this.tolerance=tolerance;this.permission=permission;
        if(AdvancedSettings.WHEEL_TICKS_PER_REV!=28||!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<2350)throw new IllegalStateException("Verify encoder and speed configuration");
        AppUtil app=AppUtil.getInstance(); OpModeManagerImpl mgr=OpModeManagerImpl.getOpModeManagerOfActivity(app.getRootActivity());
        if(mgr==null)mgr=OpModeManagerImpl.getOpModeManagerOfActivity(app.getActivity());
        if(mgr==null||mgr.getActiveOpMode()!=owner)throw new IllegalStateException("OpMode ownership unavailable");manager=mgr;
        motor=owner.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());
        transfer=owner.hardwareMap.get(DcMotorEx.class,"transfer");
        String[] names={"frontRight","backRight","backLeft","frontLeft"};wheels=new DcMotorEx[4];
        if(same(motor,transfer))throw new IllegalStateException("Motor alias");
        if(Math.abs(transfer.getPower())>.001||!Double.isFinite(transfer.getVelocity())||Math.abs(transfer.getVelocity())>50)throw new IllegalStateException("Transfer must be stopped");
        for(int i=0;i<4;i++){wheels[i]=owner.hardwareMap.get(DcMotorEx.class,names[i]);if(same(wheels[i],motor)||same(wheels[i],transfer))throw new IllegalStateException("Motor alias");for(int j=0;j<i;j++)if(same(wheels[i],wheels[j]))throw new IllegalStateException("Wheel alias");if(!Double.isFinite(wheels[i].getVelocity())||Math.abs(wheels[i].getVelocity())>50||Math.abs(wheels[i].getPower())>.001)throw new IllegalStateException("Drive must be stopped");}
        battery=owner.hardwareMap.voltageSensor.iterator().next();volts=battery.getVoltage();raw=motor.getVelocity()*60/28;
        if(!Double.isFinite(volts)||volts<12.4||volts>16||!Double.isFinite(raw)||Math.abs(raw)>50||Math.abs(motor.getPower())>.001)throw new IllegalStateException("Battery 12.4-16 V and complete stop required");
        oldMode=motor.getMode();oldZero=motor.getZeroPowerBehavior();oldDir=motor.getDirection();
        if(oldMode==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Invalid initial mode");
        try{
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory unavailable");
            File log=File.createTempFile("FlywheelLab-ModelBlocks94-",".csv",dir);csvName=log.getName();
            csv=new BufferedWriter(new FileWriter(log));
            csv.write("t_s,rpm,filtered_rpm,regression_rpm,volts,amps,drive_amps,duty_applied,ready,first_ready_s,status,frontRight_a,backRight_a,backLeft_a,frontLeft_a,frontRight_duty,backRight_duty,backLeft_duty,frontLeft_duty,voltage_limit,at_limit\n");csv.flush();
            motor.setPower(0);motor.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            if(manager.registerListener(this)!=owner||!owner.opModeIsActive())throw new IllegalStateException("OpMode changed");
            start=last=now();status="Running";worker.scheduleWithFixedDelay(this::tick,20,35,TimeUnit.MILLISECONDS);
        }catch(Exception e){finish("Start failed: "+e.getMessage());throw e;}
    }
    private boolean permitted(){return owner.opModeIsActive()&&!owner.isStopRequested()&&permission.getAsBoolean();}
    private synchronized void tick(){
        if(closed)return;
        try{
            double t=now(),dt=t-last,elapsed=t-start;
            if(!permitted()){finish("Stopped: permission released");return;}
            if(elapsed>=duration){finish(ready&&t-last<.15?"Duration reached":"Duration reached - not ready");return;}
            if(dt<=0||dt>.25){finish("Abort: timing guard");return;}
            if(motor.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||motor.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION||Math.abs(motor.getPower()-applied)>.01||Math.abs(transfer.getPower())>.001){finish("Abort: conflicting motor command");return;}
            raw=motor.getVelocity()*60/28;volts=battery.getVoltage();amps=motor.getCurrent(CurrentUnit.AMPS);driveAmps=0;
            for(int i=0;i<wheels.length;i++){DcMotorEx wheel=wheels[i];double a=wheel.getCurrent(CurrentUnit.AMPS),d=wheel.getPower();wheelAmps[i]=a;wheelDuty[i]=d;if(!Double.isFinite(a)||a<0||a>=3||!Double.isFinite(d)||Math.abs(d)>.20001){finish("Abort: drive guard");return;}driveAmps+=a;}
            if(!Double.isFinite(volts)||volts<11.5||volts>16||!Double.isFinite(raw)||raw< -100||Math.abs(raw)>=2350||!Double.isFinite(amps)||amps<0||amps>=7.5||amps+driveAmps>=10){finish("Abort: electrical/RPM guard");return;}
            if(amps>=6){if(Double.isNaN(overSince))overSince=t;else if(t-overSince>=.25){finish("Abort: sustained current guard");return;}}else overSince=Double.NaN;
            if(elapsed>2&&applied>.30&&raw<100){finish("Abort: no speed guard");return;}
            filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-dt/.12));
            regression=estimator.update(elapsed,motor.getCurrentPosition());
            if(readyBand(raw,filtered,tolerance)){if(Double.isNaN(stableSince))stableSince=t;ready=t-stableSince>=.5;}else{stableSince=Double.NaN;ready=false;}
            if(ready&&Double.isNaN(firstReady))firstReady=elapsed;
            write(elapsed,"Running");
            double next=pi.update(2250,filtered,volts,dt);
            if(!permitted()||now()-t>.25||now()-start>=duration){finish("Stopped: permission/time");return;}
            motor.setPower(next);applied=next;last=t;
        }catch(Exception e){finish("Abort: "+e.getClass().getSimpleName());}
    }
    private void write(double t,String state)throws IOException{if(csv!=null){csv.write(String.format(Locale.US,"%.6f,%.3f,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%b,%.4f,%s,%.3f,%.3f,%.3f,%.3f,%.5f,%.5f,%.5f,%.5f,%.4f,%b%n",t,raw,filtered,regression,volts,amps,driveAmps,applied,ready,firstReady,state.replace(',',';').replace('\n',' '),wheelAmps[0],wheelAmps[1],wheelAmps[2],wheelAmps[3],wheelDuty[0],wheelDuty[1],wheelDuty[2],wheelDuty[3],AdaptiveFeedforwardPI.limit(2250,volts),applied>0&&applied*volts>=AdaptiveFeedforwardPI.limit(2250,volts)-.03));csv.flush();}}
    public synchronized boolean ready(){return !closed&&permitted()&&now()-last<.15&&ready;}
    public synchronized boolean running(){return !closed;}
    public synchronized double rpm(){return filtered;}
    public synchronized String csvName(){return csvName;}
    public synchronized double firstReady(){return firstReady;}
    public synchronized String status(){return status;}
    public synchronized double elapsed(){return Math.max(0,now()-start);}
    public synchronized boolean owns(LinearOpMode o){return owner==o;}
    private synchronized void finish(String why){
        if(closed)return;closed=true;ready=false;status=why;
        try{motor.setPower(0);}catch(RuntimeException e){status+="; zero failed";}
        try{motor.setMode(oldMode);motor.setDirection(oldDir);motor.setZeroPowerBehavior(oldZero);}catch(RuntimeException e){status+="; restore failed";}
        try{motor.setPower(0);}catch(RuntimeException e){status+="; final zero failed";}
        worker.shutdown();
        try{write(start==0?0:elapsed(),status);}catch(IOException e){status+="; write failed";}
        if(csv!=null)try{csv.close();}catch(IOException e){status+="; close failed";}
        // Listener stays registered only until OpMode manager's weak reference expires;
        // unregister outside the lifecycle callbacks to avoid SDK lock inversions.
    }
    @Override public void close(){finish("Stopped: requested");}
    @Override public void onOpModePreInit(OpMode next){finish("Stopped: next OpMode");}
    @Override public void onOpModePreStart(OpMode starting){}
    @Override public void onOpModePostStop(OpMode stopped){if(stopped==owner)finish("Stopped: OpMode ended");}
}
