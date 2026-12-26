package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.advanced.LabFlywheel;
import java.io.IOException;
import java.util.Locale;

/** Repeatable supervised trials; fresh CSV and local origin per trial. Never modifies calibration constants. */
@TeleOp(name="V6.8 - Robot Laboratory",group="Diagnostics")
public final class RobotLaboratory extends LinearOpMode {
    enum Mode { TRANSLATION_RAMP, TRANSLATION_PULSE, ROTATION_RAMP, ROTATION_PULSE,
        COUPLED_PULSE, ENDPOINT_12IN, STATIONARY, MANUAL_POSE, FLYWHEEL_ONLY, FLYWHEEL_AND_DRIVE, TURN_ENDPOINT_90 }
    private static final double CAP=.35, MIN_V=10.5, RPM=2250, TRAVEL=12, TURN=35;
    private Mode mode=Mode.TRANSLATION_RAMP;
    private int angle=0, powerStep=10, turnSign=1;
    private MecanumDrive drive;
    private DcMotorEx[] motors;
    private LabFlywheel fly;
    private LabCsv csv;
    private long start,lastSample,lastWrite,lastFlush;
    private Pose2d origin;
    private double x,y,yaw,prevX,prevY,prevH,vx,vy,w,accel,prevAlongSpeed,volts,baselineV,minV;
    private double ux,uy,along,cross,cmdX,cmdY,cmdW,peakSpeed,peakYawRate,cutAlong,cutYaw,breakaway=Double.NaN;
    private double peakPower,loopMs,peakLoopMs,sampleDt,flyRpm=Double.NaN,flyA=Double.NaN;
    private double baselineFlyReadyTime=Double.NaN;
    private int[] zeroTicks;
    private String status="Not run", filename="Not created";
    private boolean armed=false;
    private int savedTrials=0;
    private LabGuide guide;
    private boolean guided=true, counted=false;
    private String exportStatus="Not exported";
    private void applyPreset(){LabGuide.Preset p=guide.selected();mode=Mode.valueOf(p.mode);angle=p.angle;powerStep=p.power/2;turnSign=p.sign;armed=false;}
    private String lastSaved="None";
    private boolean rotate(){return mode==Mode.ROTATION_RAMP||mode==Mode.ROTATION_PULSE;}
    private boolean ramp(){return mode==Mode.TRANSLATION_RAMP||mode==Mode.ROTATION_RAMP;}
    private boolean passive(){return mode==Mode.STATIONARY||mode==Mode.MANUAL_POSE;}
    private boolean loaded(){return mode==Mode.FLYWHEEL_ONLY||mode==Mode.FLYWHEEL_AND_DRIVE;}
    private double seconds(){return (System.nanoTime()-start)*1e-9;}
    private double selectedPower(){return powerStep*.02;}
    private boolean held(){return opModeIsActive() && gamepad1.right_bumper && !gamepad1.back;}
    @Override public void runOpMode(){
        try {
            guide=new LabGuide(); guide.load(); applyPreset();
            menu(true);
            while(opModeIsActive()) {
                if(!menu(false)) break;
                runTrial();
                // No motor commands in the results/menu screens. An explicit X press
                // and a new RB press are required for each additional trial.
                armed=false;
                boolean xWas=gamepad1.x;
                while(opModeIsActive()) {
                    boolean xNow=gamepad1.x;
                    if(xNow&&!xWas) {if(guided){guide.nextPending();applyPreset();} break;}
                    xWas=xNow;
                    summary(); sleep(50);
                }
            }
        } finally {stopAll();}
    }
    private void resetTrialState(){
        // Never carry timestamps, peaks, baselines or hardware handles across trials.
        drive=null; motors=null; fly=null; csv=null; origin=null; zeroTicks=null;
        start=lastSample=lastWrite=lastFlush=0;
        x=y=yaw=prevX=prevY=prevH=vx=vy=w=accel=prevAlongSpeed=0;
        volts=baselineV=minV=Double.NaN;
        ux=uy=along=cross=cmdX=cmdY=cmdW=peakSpeed=peakYawRate=cutAlong=cutYaw=0;
        peakPower=loopMs=peakLoopMs=sampleDt=0;
        breakaway=flyRpm=flyA=baselineFlyReadyTime=Double.NaN;
        status="Not run"; filename="Not created"; counted=false;
    }
    private void runTrial(){
        stopAll(); resetTrialState();
        try {
            if(!held()) {status="Released before trial";return;}
            if(loaded()&&!armed) throw new IllegalStateException("Unloaded shooter confirmation required");
            prompt("Initializing; keep robot still and hold RB");
            drive=FieldOdometry.create(this,new Pose2d(0,0,0));
            motors=new DcMotorEx[]{drive.leftFront,drive.leftBack,drive.rightBack,drive.rightFront};
            stopDrive();
            if(!(drive.localizer instanceof PinpointLocalizer)) throw new IllegalStateException("Pinpoint required");
            if(!held()){status="Released during initialization; no trial";return;}
            if(loaded()) fly=new LabFlywheel(hardwareMap);
            if(!held()){status="Released during initialization; no trial";return;}
            csv=new LabCsv("RobotLab", "mode,angle_deg,turn_sign,selected_power,event,status,t_s,loop_ms,x_in,y_in,yaw_deg,along_in,cross_in,vx_ips,vy_ips,omega_dps,along_accel_ips2,cmd_x,cmd_y,cmd_turn,volts,flywheel_rpm,flywheel_amps,fl_power,bl_power,br_power,fr_power,fl_ticks,bl_ticks,br_ticks,fr_ticks,fl_ticks_s,bl_ticks_s,br_ticks_s,fr_ticks_s,fl_amps,bl_amps,br_amps,fr_amps,controller_version");
            filename=csv.file.getName();
            origin=pose(); zeroTicks=new int[4]; for(int i=0;i<4;i++)zeroTicks[i]=motors[i].getCurrentPosition();
            ux=Math.cos(Math.toRadians(angle)); uy=Math.sin(Math.toRadians(angle));
            baselineV=drive.voltageSensor.getVoltage(); minV=baselineV;
            start=lastSample=System.nanoTime();
            if(!validV(baselineV))throw new IllegalStateException("Invalid/low battery");
            status="Running"; sample("baseline",true);
            if(mode==Mode.ENDPOINT_12IN||mode==Mode.TURN_ENDPOINT_90) endpoint(); else trial();
            stopAll(); sample("cut",true); cutAlong=along;cutYaw=yaw;
            if(opModeIsActive()) {
                double until=seconds()+.65;
                while(opModeIsActive()&&seconds()<until&&!gamepad1.back){sample("settle",false);sleep(20);}
            }
            sample("final",true); csv.flush();
        } catch(Exception ex){status="Abort: "+ex.getMessage();stopAll(); if(csv!=null&&origin!=null&&zeroTicks!=null&&start!=0)try{sample("abort",true);}catch(Exception ignored){status+="; final sample unavailable";}}
        finally {
            stopAll();
            if(csv!=null) {
                try {csv.close(); savedTrials++; lastSaved=filename; counted=guide.register(csv.file,false);}
                catch(IOException e){status+="; CSV close failed";}
                finally {csv=null;}
            }
        }
    }
    private boolean menu(boolean beforeStart){
        boolean l=gamepad1.dpad_left,r=gamepad1.dpad_right,u=gamepad1.dpad_up,d=gamepad1.dpad_down;
        boolean a=gamepad1.a,b=gamepad1.b,yButton=gamepad1.y,rb=gamepad1.right_bumper;
        boolean lb=gamepad1.left_bumper,ls=gamepad1.left_stick_button,rs=gamepad1.right_stick_button;
        while(beforeStart?(!isStarted()&&!isStopRequested()):opModeIsActive()){
            // No configuration changes while RB is held, even before a trial begins.
            boolean rbNow=gamepad1.right_bumper;
            if(!rbNow){
                if(gamepad1.left_bumper&&!lb){guided=!guided;armed=false;if(guided){guide.firstPending();applyPreset();}}
                if(gamepad1.left_stick_button&&!ls){guide.history=!guide.history;armed=false;if(guided){guide.firstPending();applyPreset();}}
                if(gamepad1.right_stick_button&&!rs){try{exportStatus=guide.export().getName();}catch(IOException e){exportStatus="Export failed: "+e.getMessage();}}
                if(guided){
                    if(gamepad1.dpad_right&&!r){guide.step(1);applyPreset();}
                    if(gamepad1.dpad_left&&!l){guide.step(-1);applyPreset();}
                }else{
                    if(gamepad1.dpad_right&&!r){mode=Mode.values()[(mode.ordinal()+1)%Mode.values().length];armed=false;}
                    if(gamepad1.dpad_left&&!l){mode=Mode.values()[(mode.ordinal()+Mode.values().length-1)%Mode.values().length];armed=false;}
                    if(gamepad1.dpad_up&&!u)powerStep=Math.min(17,powerStep+1);
                    if(gamepad1.dpad_down&&!d)powerStep=Math.max(4,powerStep-1);
                    if(gamepad1.a&&!a)angle=(angle+45)%360;
                    if(gamepad1.b&&!b)turnSign=-turnSign;
                }
                if(gamepad1.y&&!yButton&&loaded())armed=!armed;
            }
            l=gamepad1.dpad_left;r=gamepad1.dpad_right;u=gamepad1.dpad_up;d=gamepad1.dpad_down;a=gamepad1.a;b=gamepad1.b;yButton=gamepad1.y;
            lb=gamepad1.left_bumper;ls=gamepad1.left_stick_button;rs=gamepad1.right_stick_button;
            if(!beforeStart&&rbNow&&!rb&&!gamepad1.back&&(!loaded()||armed)&&(!guided||guide.done()<guide.total()))return true;
            rb=rbNow;
            telemetry.addLine("V7 | Clear >=36 in all sides; no people nearby.");
            telemetry.addData("Menu",guided?"GUIDED: Dpad L/R presets":"MANUAL: Dpad L/R mode, U/D power; A angle; B turn");
            telemetry.addData("Guide progress", "%d / %d usable trials",guide.done(),guide.total());
            if(guided&&guide.done()==guide.total())telemetry.addLine("Guide complete! Export ZIP or LB for manual extra trials.");
            if(guided){LabGuide.Preset p=guide.selected();telemetry.addData("Preset", "%d/%d | %d/%d recorded",guide.index+1,guide.presets.size(),p.count(guide.history),p.goal);}
            telemetry.addData("Mode",mode); telemetry.addData("Angle / power / turn", "%d / %.0f%% / %d",angle,selectedPower()*100,turnSign);
            telemetry.addData("Prior CSV matches", "%d (%s); unreadable %d",guide.imported,guide.history?"included":"excluded",guide.unreadable);
            telemetry.addData("Saved this session",savedTrials); telemetry.addData("Export",exportStatus);
            telemetry.addLine("LB toggles guide/manual; L-stick click toggles prior CSVs; R-stick click exports ZIP.");
            if(loaded()){telemetry.addLine("REMOVE ALL BALLS. Secure launcher. Y confirms unloaded for this trial.");telemetry.addData("Unloaded confirmed",armed);}
            telemetry.addLine(beforeStart?"START once to open live menu.":"Reposition safely. Release RB, then hold RB for next trial.");
            telemetry.addLine("Release RB or BACK to stop; X returns from results."); telemetry.update();sleep(50);
        }
        return false;
    }
    private void trial() throws IOException {
        double duration=passive()? (mode==Mode.STATIONARY?10:15):ramp()?5.3:mode==Mode.FLYWHEEL_ONLY?5:mode==Mode.FLYWHEEL_AND_DRIVE?5.2:1.2;
        double driveStart=mode==Mode.FLYWHEEL_AND_DRIVE?Double.NaN:0;
        while(held()){
            sample("active",false); String fault=guard();if(fault!=null){status=fault;break;}
            double t=seconds();
            if(ramp()&&Double.isNaN(breakaway)&&(rotate()?Math.abs(yaw)>=1:along>=.20)&&peakPower>0){breakaway=peakPower;status="Breakaway detected";break;}
            if(t>=duration){status="Duration reached";break;}
            if(loaded()){
                fly.update(RPM);flyRpm=fly.rpm();flyA=fly.amps();
                if(fly.ready()&&Double.isNaN(baselineFlyReadyTime))baselineFlyReadyTime=t;
                if(mode==Mode.FLYWHEEL_AND_DRIVE&&Double.isNaN(driveStart)&&fly.ready())driveStart=t;
                if(mode==Mode.FLYWHEEL_AND_DRIVE&&Double.isNaN(driveStart)&&t>4){status="Abort: flywheel not ready";break;}
            }
            double p=ramp()?Math.min(CAP,.08+.02*Math.floor(t/.35)):selectedPower();
            if(passive()||mode==Mode.FLYWHEEL_ONLY||(mode==Mode.FLYWHEEL_AND_DRIVE&&Double.isNaN(driveStart)))p=0;
            if(mode==Mode.FLYWHEEL_AND_DRIVE&&!Double.isNaN(driveStart)&&t-driveStart>=1.2){status="Loaded pulse complete";break;}
            if(rotate())command(0,0,p*turnSign);else if(mode==Mode.COUPLED_PULSE)command(ux*p,uy*p,.35*p*turnSign);else command(ux*p,uy*p,0);
            sleep(20);
        }
        if(status.equals("Running"))status="Operator release/STOP";
    }
    private void endpoint() throws IOException {
        final OdometryMotion motion=new OdometryMotion(this,drive,true);
        final String[] fault={null};
        final boolean turnEndpoint=mode==Mode.TURN_ENDPOINT_90;
        final OdometryMotion.Move move=turnEndpoint
                ? OdometryMotion.Move.turn("Lab 90 degree turn",90*turnSign,0,0,selectedPower())
                : OdometryMotion.Move.drive("Lab endpoint",12*ux,12*uy,0,ux,uy,Math.abs(uy)<1e-6,selectedPower());
        OdometryMotion.Result result=motion.run(move,()->{
            if(!held()){fault[0]="Operator release/STOP";return true;}
            try{sample("controller",false);if(Math.hypot(x,y)>(turnEndpoint?3:15)||Math.abs(yaw)>(turnEndpoint?100:12)||!validV(volts)||seconds()>8){fault[0]="Endpoint safety limit";return true;}}
            catch(Exception e){fault[0]="Sample failure: "+e.getMessage();return true;}
            return false;
        },r->{});
        status=fault[0]!=null?fault[0]:result.status; if(result.complete&&fault[0]==null)status="Controller complete: "+result.status;
    }
    private Pose2d pose(){drive.updatePoseEstimate();Pose2d p=drive.localizer.getPose();if(!Double.isFinite(p.position.x)||!Double.isFinite(p.position.y)||!Double.isFinite(p.heading.toDouble()))throw new IllegalStateException("Invalid pose");return p;}
    private void sample(String event,boolean force)throws IOException {
        long now=System.nanoTime(); if(!force&&now-lastSample<18_000_000)return;
        Pose2d p=pose(); double h=origin.heading.toDouble(),dx=p.position.x-origin.position.x,dy=p.position.y-origin.position.y;
        x=dx*Math.cos(h)+dy*Math.sin(h);y=-dx*Math.sin(h)+dy*Math.cos(h);yaw=Math.toDegrees(Math.IEEEremainder(p.heading.toDouble()-h,2*Math.PI));
        along=x*ux+y*uy;cross=-x*uy+y*ux;
        sampleDt=(now-lastSample)*1e-9;loopMs=sampleDt*1000;peakLoopMs=Math.max(peakLoopMs,loopMs);
        if(sampleDt>.005){vx=(x-prevX)/sampleDt;vy=(y-prevY)/sampleDt;w=Math.IEEEremainder(yaw-prevH,360)/sampleDt;double av=vx*ux+vy*uy;accel=(av-prevAlongSpeed)/sampleDt;prevAlongSpeed=av;peakSpeed=Math.max(peakSpeed,Math.hypot(vx,vy));peakYawRate=Math.max(peakYawRate,Math.abs(w));}
        prevX=x;prevY=y;prevH=yaw;lastSample=now;volts=drive.voltageSensor.getVoltage();if(Double.isFinite(volts))minV=Math.min(minV,volts);
        if(!force&&now-lastWrite<80_000_000)return;lastWrite=now;
        Object[] row=new Object[40];int i=0;
        for(Object v:new Object[]{mode,angle,turnSign,selectedPower(),event,status,seconds(),loopMs,x,y,yaw,along,cross,vx,vy,w,accel,cmdX,cmdY,cmdW,volts,flyRpm,flyA})row[i++]=v;
        for(DcMotorEx m:motors)row[i++]=m.getPower();
        for(int j=0;j<4;j++)row[i++]=motors[j].getCurrentPosition()-zeroTicks[j];
        for(DcMotorEx m:motors)row[i++]=m.getVelocity();
        for(DcMotorEx m:motors)row[i++]=current(m);
        row[i++]="V7.0";
        // 40 columns: 23 base + 16 motor values + controller version.
        csv.row(row);if(force||now-lastFlush>500_000_000){csv.flush();lastFlush=now;}
        telemetry.addData("Mode / status",mode+" / "+status);telemetry.addData("Pose x/y/yaw","%.2f / %.2f / %.2f",x,y,yaw);telemetry.addData("Voltage / speed","%.2f / %.2f",volts,Math.hypot(vx,vy));telemetry.addData("CSV",filename);telemetry.update();
    }
    private String guard(){if(!validV(volts))return "Abort: invalid/low voltage";if(passive())return null;
        if(Math.hypot(x,y)>=TRAVEL)return "Travel cutoff";if(Math.abs(yaw)>=TURN)return "Rotation cutoff";
        if(rotate()&&Math.hypot(x,y)>3)return "Abort: rotation drift";
        if(!rotate()&&mode!=Mode.COUPLED_PULSE&&(Math.abs(cross)>2.5||Math.abs(yaw)>8||along<-.5))return "Abort: off course";
        if(mode==Mode.FLYWHEEL_ONLY&&Math.hypot(x,y)>.5)return "Abort: unexpected motion";return null;}
    private static boolean validV(double v){return Double.isFinite(v)&&v>=MIN_V&&v<=16;}
    private static double current(DcMotorEx m){try{return m.getCurrent(CurrentUnit.AMPS);}catch(RuntimeException e){return Double.NaN;}}
    private void command(double a,double b,double c){if(!held()){stopDrive();return;}double scale=Math.max(1,(Math.abs(a)+Math.abs(b)+Math.abs(c))/CAP);cmdX=a/scale;cmdY=b/scale;cmdW=c/scale;peakPower=Math.max(peakPower,Math.abs(cmdX)+Math.abs(cmdY)+Math.abs(cmdW));drive.setDrivePowers(new PoseVelocity2d(new Vector2d(cmdX,cmdY),cmdW));}
    private void stopDrive(){cmdX=cmdY=cmdW=0;if(motors!=null)for(DcMotorEx m:motors)try{m.setPower(0);}catch(RuntimeException e){status+="; motor stop error";}}
    private void stopAll(){stopDrive();if(fly!=null){try{fly.close();}catch(RuntimeException e){status+="; flywheel stop error";}fly=null;flyRpm=flyA=Double.NaN;}}
    private void prompt(String s){telemetry.addLine(s);telemetry.addData("Mode",mode);telemetry.addData("CSV",filename);telemetry.update();}
    private void summary(){telemetry.addData("Result",status);telemetry.addData("Mode / angle",mode+" / "+angle);telemetry.addData("Final x/y/yaw","%.2f / %.2f / %.2f",x,y,yaw);telemetry.addData("Breakaway wheel cap",Double.isFinite(breakaway)?String.format(Locale.US,"%.1f%%",breakaway*100):"not measured");telemetry.addData("Peak raw speed / yaw rate","%.1f in/s / %.1f deg/s",peakSpeed,peakYawRate);telemetry.addData("Cut to final along / yaw","%.2f in / %.2f deg",along-cutAlong,yaw-cutYaw);telemetry.addData("Idle/min battery","%.2f / %.2f",baselineV,minV);telemetry.addData("Flywheel ready s",baselineFlyReadyTime);telemetry.addData("CSV",filename);telemetry.addData("Saved CSVs this session",savedTrials);telemetry.addData("Last saved CSV",lastSaved);telemetry.addData("Guide credit",counted?"Usable matching CSV":"Not counted (unmatched/incomplete; CSV retained)");telemetry.addData("Guide progress", "%d/%d",guide.done(),guide.total());telemetry.addLine("Record physical endpoint + surface/load. X = next pending preset (or manual menu); STOP = exit.");telemetry.update();}
}
