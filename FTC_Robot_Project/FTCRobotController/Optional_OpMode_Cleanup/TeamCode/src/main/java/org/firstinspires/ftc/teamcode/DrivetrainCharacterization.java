package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import java.util.Locale;

/** One supervised, bounded translation experiment per START. No changes to movement tuning. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled // Superseded diagnostic; remove this annotation to restore.
@Autonomous(name="V6.3 - Foam drivetrain lab", group="Diagnostics")
public final class DrivetrainCharacterization extends LinearOpMode {
    private static final String TAG = "V63DriveLab";
    private static final double CAP = 0.35, TRAVEL_LIMIT = 10.0;
    private static final double STEP = 0.02, STEP_TIME = 0.35, FIRST = 0.08;
    private static final double FIXED_TIME = 1.2, RAMP_TIME = 5.3;
    private static final double MIN_VOLTAGE = 10.5;
    private MecanumDrive drive;
    private DcMotorEx[] motors;
    private boolean ramp = true;
    private int direction = 0, powerSteps = 10; // 0.20
    private double ux, uy;
    private Pose2d origin;
    private double along, cross, yaw, radius, volts;
    private double idleVoltage, minVoltage, peakSpeed, lastSpeed, breakaway = Double.NaN;
    private double applied, onTime, atCut, brakeTravel = Double.NaN;
    private int samples;
    private int[] ticks0;
    private String status = "Not run";

    @Override public void runOpMode() {
        try {
            boolean l=false,r=false,u=false,d=false;
            while (!isStarted() && !isStopRequested()) {
                if(gamepad1.dpad_left && !l) direction=(direction+1)%8;
                if(gamepad1.dpad_right && !r) direction=(direction+7)%8;
                if(gamepad1.dpad_up && !u) powerSteps=Math.min(17,powerSteps+1);
                if(gamepad1.dpad_down && !d) powerSteps=Math.max(4,powerSteps-1);
                l=gamepad1.dpad_left; r=gamepad1.dpad_right; u=gamepad1.dpad_up; d=gamepad1.dpad_down;
                if(gamepad1.a) ramp=true;
                if(gamepad1.b) ramp=false;
                telemetry.addLine("Competition foam calibration: clear at least 36 in in every direction.");
                telemetry.addLine("One trial per START. D-pad L/R: direction; A: ramp; B: fixed.");
                telemetry.addLine("D-pad up/down: fixed power. Hold right bumper AFTER START to move; release to stop.");
                telemetry.addData("Mode / direction", "%s / %d deg", ramp?"Breakaway ramp":"Fixed pulse",direction*45);
                telemetry.addData("Fixed power / hard cap", "%.0f%% / %.0f%%",100*fixedPower(),100*CAP);
                telemetry.update(); sleep(50);
            }
            if(!opModeIsActive()) return;
            // Uses exactly the V6 hybrid localizer and tested motor mapping.
            drive=FieldOdometry.create(this,new Pose2d(0,0,0));
            motors=new DcMotorEx[]{drive.leftFront,drive.leftBack,drive.rightBack,drive.rightFront};
            stopDrive();
            if(!(drive.localizer instanceof PinpointLocalizer)) throw new IllegalStateException("Pinpoint required for this lab");
            while(opModeIsActive() && gamepad1.right_bumper) { prompt("Release right bumper to arm"); sleep(30); }
            while(opModeIsActive() && !gamepad1.right_bumper) { prompt("Ready: hold right bumper to run one trial"); sleep(30); }
            if(!opModeIsActive()) return;
            origin=samplePose();
            double a=Math.toRadians(direction*45);
            ux=Math.cos(a); uy=Math.sin(a);
            idleVoltage=drive.voltageSensor.getVoltage(); minVoltage=idleVoltage;
            if(!validVoltage(idleVoltage)) throw new IllegalStateException("Battery voltage unavailable or too low");
            ticks0=ticks();
            runTrial();
            while(opModeIsActive()) { summary(); sleep(100); }
        } catch(RuntimeException ex) {
            status="Aborted: "+ex.getMessage();
            RobotLog.ww(TAG,status);
            stopDrive();
            while(opModeIsActive()) { summary(); sleep(100); }
        } finally { stopDrive(); }
    }

    private void runTrial() {
        ElapsedTime clock=new ElapsedTime();
        double previousTime=0, previousAlong=0, logTime=-1, maxTime=ramp?RAMP_TIME:FIXED_TIME;
        double detectedAt=Double.NaN;
        status="Running";
        RobotLog.ii(TAG,"START mode=%s direction=%d idleV=%.3f fixed=%.3f",ramp?"ramp":"fixed",direction*45,idleVoltage,fixedPower());
        try {
            while(opModeIsActive() && gamepad1.right_bumper) {
                double t=clock.seconds();
                read();
                String fault=guard();
                if(fault!=null) { status=fault; break; }
                if(t-previousTime>=0.20) {
                    lastSpeed=(along-previousAlong)/(t-previousTime);
                    peakSpeed=Math.max(peakSpeed,lastSpeed);
                    previousTime=t; previousAlong=along;
                }
                // Detect a small net displacement, not a single noisy encoder increment.
                if(Double.isNaN(breakaway) && along>=0.20 && applied>0) {
                    breakaway=applied; detectedAt=t;
                }
                if(ramp && Double.isFinite(detectedAt)) { status="Breakaway detected"; break; }
                if(t>=maxTime) { status=ramp?"Ramp complete; no breakaway":"Fixed pulse complete"; break; }
                double p=ramp?Math.min(CAP,FIRST+STEP*Math.floor(t/STEP_TIME)):fixedPower();
                // Log the command that produced the sampled motion, before changing it.
                double samplePower=applied;
                command(p); applied=p;
                if(t-logTime>=0.10) {
                    logTime=t; samples++;
                    RobotLog.ii(TAG,"SAMPLE t=%.3f p=%.3f V=%.3f along=%.3f cross=%.3f yaw=%.3f speed=%.3f",t,samplePower,volts,along,cross,yaw,lastSpeed);
                    telemetry.addData("Mode / direction", "%s / %d",ramp?"Ramp":"Fixed",direction*45);
                    telemetry.addData("Power / voltage", "%.1f%% / %.2f V",100*p,volts);
                    telemetry.addData("Along / cross / yaw", "%.2f / %.2f / %.1f",along,cross,yaw);
                    telemetry.addData("Window speed", "%.2f in/s",lastSpeed);
                    telemetry.update();
                }
                sleep(20);
            }
            if(!opModeIsActive()) status="STOP requested";
            else if(!gamepad1.right_bumper && status.equals("Running")) status="Operator released bumper";
        } finally {
            stopDrive(); onTime=clock.seconds(); atCut=along;
        }
        // Observe zero-power braking only; never re-energize the motors.
        ElapsedTime settle=new ElapsedTime();
        while(opModeIsActive() && settle.seconds()<0.5) {
            read();
            if(radius>TRAVEL_LIMIT+3 || !validVoltage(volts)) break;
            sleep(20);
        }
        brakeTravel=along-atCut;
        RobotLog.ii(TAG,"END status=%s powered_s=%.3f breakaway=%.3f peak_window_ips=%.3f cut_along=%.3f brake_along=%.3f minV=%.3f",status,onTime,breakaway,peakSpeed,atCut,brakeTravel,minVoltage);
        if(ticks0!=null) { int[] end=ticks(); RobotLog.ii(TAG,"TICKS FL=%d BL=%d BR=%d FR=%d",end[0]-ticks0[0],end[1]-ticks0[1],end[2]-ticks0[2],end[3]-ticks0[3]); }
    }

    private Pose2d samplePose() {
        drive.updatePoseEstimate();
        Pose2d p=drive.localizer.getPose();
        if(!Double.isFinite(p.position.x)||!Double.isFinite(p.position.y)||!Double.isFinite(p.heading.toDouble())) throw new IllegalStateException("Invalid odometry");
        return p;
    }
    private void read() {
        Pose2d p=samplePose();
        double h=origin.heading.toDouble(), dx=p.position.x-origin.position.x, dy=p.position.y-origin.position.y;
        double x=dx*Math.cos(h)+dy*Math.sin(h), y=-dx*Math.sin(h)+dy*Math.cos(h);
        along=x*ux+y*uy; cross=-x*uy+y*ux; radius=Math.hypot(x,y);
        yaw=Math.toDegrees(Math.IEEEremainder(p.heading.toDouble()-h,2*Math.PI));
        volts=drive.voltageSensor.getVoltage();
        if(Double.isFinite(volts) && status.equals("Running")) minVoltage=Math.min(minVoltage,volts);
    }
    private String guard() {
        if(!validVoltage(volts)) return "Abort: low/invalid voltage";
        if(radius>=TRAVEL_LIMIT) return "Travel limit reached";
        if(Math.abs(cross)>2.0 || Math.abs(yaw)>6.0 || along< -0.5) return "Abort: off course";
        return null;
    }
    private static boolean validVoltage(double v) { return Double.isFinite(v)&&v>=MIN_VOLTAGE&&v<=16; }
    private double fixedPower() { return powerSteps*0.02; }
    private void command(double p) {
        double scale=Math.min(CAP,Math.max(0,p))/(Math.abs(ux)+Math.abs(uy));
        drive.setDrivePowers(new PoseVelocity2d(new Vector2d(ux*scale,uy*scale),0));
    }
    private void stopDrive() {
        if(drive!=null) {
            DcMotorEx[] all={drive.leftFront,drive.leftBack,drive.rightBack,drive.rightFront};
            for(DcMotorEx m:all) try {m.setPower(0);} catch(RuntimeException ex) {RobotLog.ww(TAG,"Motor stop failed: "+ex.getMessage());}
        }
    }
    private int[] ticks() { int[] v=new int[4]; for(int i=0;i<4;i++) v[i]=motors[i].getCurrentPosition(); return v; }
    private void prompt(String msg) { telemetry.addLine(msg); telemetry.addData("Mode / direction", "%s / %d",ramp?"Ramp":"Fixed",direction*45); telemetry.update(); }
    private void summary() {
        telemetry.addData("Result",status);
        telemetry.addData("Mode / direction", "%s / %d deg",ramp?"Ramp":"Fixed",direction*45);
        telemetry.addData(ramp?"Breakaway estimate":"Power at motion detection",Double.isFinite(breakaway)?String.format(Locale.US,"%.1f%%",100*breakaway):"Not detected");
        telemetry.addData("Idle / min voltage", "%.2f / %.2f V",idleVoltage,minVoltage);
        telemetry.addData("Peak 0.2s-window speed", "%.2f in/s",peakSpeed);
        telemetry.addData("Powered duration", "%.2f s",onTime);
        telemetry.addData("Along at cut / final", "%.2f / %.2f in",atCut,along);
        telemetry.addData("Brake travel / cross", "%.2f / %.2f in",brakeTravel,cross);
        telemetry.addData("Final yaw", "%.2f deg",yaw);
        telemetry.addData("Log samples",samples);
        telemetry.addLine("Measure actual distance; log surface, load, seam and wheel condition. STOP to repeat.");
        telemetry.update();
    }
}
