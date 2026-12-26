package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.*;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import java.io.*;
import java.util.Locale;

/** Single-threaded stationary shooter. Exclusive owner of launch1 and transfer for this call. */
public final class ReadyShotRoutine {
    private ReadyShotRoutine(){}
    public static final double PARK_AT=24.5,MAX_SESSION=20.5;
    public static final class Result {
        public final int started,completed;public final String status;public final boolean ok;
        Result(int started,int completed,String status,boolean ok){this.started=started;this.completed=completed;this.status=status;this.ok=ok;}
    }
    private static double now(){return System.nanoTime()*1e-9;}
    private static boolean same(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private static boolean stopped(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static boolean idle(DcMotorEx m){return Double.isFinite(m.getPower())&&Math.abs(m.getPower())<=.001&&Double.isFinite(m.getVelocity())&&Math.abs(m.getVelocity())<=50;}
    private static boolean allowed(LinearOpMode op){return op.opModeIsActive()&&!op.isStopRequested()&&!op.gamepad1.back&&!Thread.currentThread().isInterrupted();}
    public static Result run(LinearOpMode op,double elapsedAtEntry,double pulseMs,double tolerance,int attempts){
        if(op==null||!allowed(op)||!Double.isFinite(elapsedAtEntry)||elapsedAtEntry<0||elapsedAtEntry>=PARK_AT)return new Result(0,0,"No active time budget",false);
        double entered=now(),end=Math.min(entered+PARK_AT-elapsedAtEntry,entered+MAX_SESSION);
        ReadyShotSequence seq;
        try{seq=new ReadyShotSequence(pulseMs,end-entered,attempts,tolerance);}catch(IllegalArgumentException e){return new Result(0,0,e.getMessage(),false);}
        DcMotorEx fly=null,transfer=null;DcMotor.RunMode oldMode=null;DcMotor.ZeroPowerBehavior oldZero=null;DcMotorSimple.Direction oldDirection=null;
        boolean owns=false,cleanup=true;BufferedWriter log=null;double raw=0,filtered=0,volts=0,amps=0,transferAmps=0,duty=0,feed=0;
        try{
            if(AdvancedSettings.WHEEL_TICKS_PER_REV!=28||!Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM)||AdvancedSettings.MAX_WHEEL_RPM<2350)throw new IllegalStateException("Verify 28-count encoder and speed limit");
            fly=op.hardwareMap.get(DcMotorEx.class,AdvancedSettings.FLYWHEEL_MOTOR.trim());transfer=op.hardwareMap.get(DcMotorEx.class,"transfer");
            if(same(fly,transfer)||!stopped(fly)||!stopped(transfer))throw new IllegalStateException("Flywheel/transfer must be distinct and stopped");
            DcMotorEx[] wheels=new DcMotorEx[4];String[] names={"frontRight","backRight","backLeft","frontLeft"};
            for(int i=0;i<4;i++){wheels[i]=op.hardwareMap.get(DcMotorEx.class,names[i]);if(same(wheels[i],fly)||same(wheels[i],transfer)||!idle(wheels[i]))throw new IllegalStateException("Drivetrain must be stopped and separate");for(int j=0;j<i;j++)if(same(wheels[i],wheels[j]))throw new IllegalStateException("Drive motor alias");}
            // Existing timed auto uses testmotor1 for intake. Never energize it here.
            DcMotorEx intake=op.hardwareMap.tryGet(DcMotorEx.class,"testmotor1");
            if(intake!=null&&(same(intake,fly)||same(intake,transfer)||!idle(intake)))throw new IllegalStateException("Intake must be stopped and separate");
            if(transfer.getMode()==DcMotor.RunMode.RUN_TO_POSITION||transfer.getMode()==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check transfer motor mode");
            VoltageSensor battery=op.hardwareMap.voltageSensor.iterator().next();volts=battery.getVoltage();if(!Double.isFinite(volts)||volts<12.4||volts>16)throw new IllegalStateException("Recharge: start voltage must be 12.4–16 V");
            String sensorName=AdvancedSettings.STAGED_BALL_SENSOR;DistanceSensor sensor=sensorName==null||sensorName.trim().isEmpty()?null:op.hardwareMap.get(DistanceSensor.class,sensorName.trim());
            double stagedDistance=AdvancedSettings.STAGED_BALL_DISTANCE;if(sensor!=null&&(!Double.isFinite(stagedDistance)||stagedDistance<=0))throw new IllegalStateException("Check staged ball sensor threshold");
            oldMode=fly.getMode();oldZero=fly.getZeroPowerBehavior();oldDirection=fly.getDirection();if(oldMode==DcMotor.RunMode.STOP_AND_RESET_ENCODER)throw new IllegalStateException("Check flywheel mode");
            File dir=AppUtil.ROBOT_DATA_DIR;if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Data directory unavailable");
            log=new BufferedWriter(new FileWriter(File.createTempFile("FlywheelLab-ReadyShot102-",".csv",dir)));
            log.write("t_s,match_elapsed_s,target_rpm,rpm,filtered_rpm,volts,flywheel_a,transfer_a,flywheel_duty,transfer_power,state,started,completed,in_band,staged,pulse_ms,status\n");log.flush();
            owns=true;transfer.setPower(0);fly.setPower(0);fly.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);fly.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);fly.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            ReadyShotController pi=new ReadyShotController();double last=now(),highSince=Double.NaN,lastDisplay=0;boolean staged=true;
            while(allowed(op)&&now()<end&&!seq.terminal()){
                op.sleep(45);double t=now(),dt=t-last;last=t;
                if(dt<=0||dt>.25){seq.abort("Loop timing guard");break;}
                if(!allowed(op)||t>=end){seq.abort("Stopped or parking deadline");break;}
                raw=fly.getVelocity()*60/28;volts=battery.getVoltage();amps=fly.getCurrent(CurrentUnit.AMPS);transferAmps=transfer.getCurrent(CurrentUnit.AMPS);
                boolean safe=Double.isFinite(raw)&&raw>=-100&&raw<2350&&Double.isFinite(volts)&&volts>=11.5&&volts<=16&&Double.isFinite(amps)&&amps>=0&&amps<7.5&&Double.isFinite(transferAmps)&&transferAmps>=0;
                if(Math.abs(fly.getPower()-duty)>.01||Math.abs(transfer.getPower()-feed)>.01||fly.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||fly.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION)safe=false;
                double motorCurrentSum=amps+transferAmps;
                for(DcMotorEx wheel:wheels){double a=wheel.getCurrent(CurrentUnit.AMPS);if(!idle(wheel)||!Double.isFinite(a)||a<0||a>=3)safe=false;motorCurrentSum+=a;}
                if(intake!=null&&!idle(intake))safe=false;
                if(!Double.isFinite(motorCurrentSum)||motorCurrentSum>=10)safe=false;
                if(amps>=6){if(Double.isNaN(highSince))highSince=t;else if(t-highSince>=.25)safe=false;}else highSince=Double.NaN;
                if(t-entered>2&&duty>.30&&raw<100)safe=false;
                if(sensor!=null){double distance=sensor.getDistance(DistanceUnit.INCH);staged=Double.isFinite(distance)&&distance>=0&&distance<=stagedDistance;}
                filtered+=(Math.max(0,raw)-filtered)*(1-Math.exp(-dt/.12));
                double nextFeed=seq.step(t-entered,raw,filtered,safe,staged);
                if(seq.terminal()||!allowed(op)||now()>=end||now()-t>.10){transfer.setPower(0);feed=0;fly.setPower(0);duty=0;if(!seq.terminal())seq.abort("Stop/deadline/stale I/O");break;}
                // Stop transfer first when a pulse ends; new power only after fresh readiness check.
                if(nextFeed==0&&feed!=0){transfer.setPower(0);feed=0;}
                double nextDuty=pi.update(filtered,volts,dt);
                if(!allowed(op)||now()>=end||now()-t>.10){seq.abort("Stop/deadline/stale I/O");break;}
                fly.setPower(nextDuty);duty=nextDuty;
                if(nextFeed!=feed){if(!allowed(op)||now()>=end||now()-t>.10){seq.abort("Stop/deadline/stale feed command");break;}transfer.setPower(nextFeed);feed=nextFeed;}
                write(log,t-entered,elapsedAtEntry,raw,filtered,volts,amps,transferAmps,duty,feed,seq,staged,pulseMs);
                if(t-lastDisplay>=.2){op.telemetry.addData("RPM / target","%.0f / 2250",filtered);op.telemetry.addData("Transfer",seq.reason());op.telemetry.addData("Feed pulses",seq.completed()+"/"+attempts);op.telemetry.addData("Park in (s)","%.1f",Math.max(0,end-now()));op.telemetry.update();lastDisplay=t;}
            }
            if(!seq.terminal())seq.abort("Stopped or parking deadline");
        }catch(Exception e){seq.abort("Abort: "+e.getClass().getSimpleName()+": "+e.getMessage());}
        finally{
            if(owns){
                try{transfer.setPower(0);}catch(RuntimeException e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
                try{fly.setMode(oldMode);fly.setDirection(oldDirection);fly.setZeroPowerBehavior(oldZero);}catch(RuntimeException e){cleanup=false;}
                try{fly.setPower(0);}catch(RuntimeException e){cleanup=false;}
            }
            if(log!=null){try{write(log,now()-entered,elapsedAtEntry,raw,filtered,volts,amps,transferAmps,0,0,seq,false,pulseMs);log.flush();}catch(IOException e){cleanup=false;}finally{try{log.close();}catch(IOException e){cleanup=false;}}}
        }
        return new Result(seq.started(),seq.completed(),seq.reason()+(cleanup?"":"; cleanup/log failure"),cleanup&&seq.state()==ReadyShotSequence.State.COMPLETE);
    }
    private static void write(BufferedWriter w,double t,double match,double raw,double filtered,double volts,double amps,double ta,double duty,double feed,ReadyShotSequence s,boolean staged,double ms)throws IOException{
        w.write(String.format(Locale.US,"%.5f,%.5f,2250,%.3f,%.3f,%.3f,%.3f,%.3f,%.5f,%.3f,%s,%d,%d,%b,%b,%.1f,%s%n",t,t+match,raw,filtered,volts,amps,ta,duty,feed,s.state(),s.started(),s.completed(),s.inBand(),staged,ms,s.reason().replace(',',';').replace('\n',' ')));
    }
}
