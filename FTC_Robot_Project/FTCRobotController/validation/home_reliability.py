"""Desktop integration test. Temporary SDK doubles and a deterministic monotonic clock."""
import csv
import os
from pathlib import Path
import subprocess
import tempfile

root = Path(__file__).resolve().parents[1]
team = "org.firstinspires.ftc.teamcode"
hw = "com.qualcomm.robotcore.hardware"
op = "com.qualcomm.robotcore.eventloop.opmode"
nav = "org.firstinspires.ftc.robotcore.external.navigation"
internal = "org.firstinspires.ftc.robotcore.internal.system"
java = Path(os.environ["JAVA_HOME"]) / "bin"


def source(package, name, body):
    f = tmp.joinpath(*package.split("."), name + ".java")
    f.parent.mkdir(parents=True, exist_ok=True)
    f.write_text(("package "+package+";\n" if package else "")+body, encoding="utf8")


with tempfile.TemporaryDirectory() as folder:
    tmp = Path(folder)
    base = root / "TeamCode/src/main/java" / team.replace(".", "/")
    for name in ["advanced/HomeShotRoutine", "advanced/HomeShotSequence", "advanced/HomeWatch","advanced/HomeCycle",
                 "advanced/HomeShotInput", "advanced/HomeLabVoltageController", "HomeShotLab"]:
        src = (base / (name+".java")).read_text(encoding="utf8")
        source("", name, src.replace("System.nanoTime()",hw+".Sim.clock"))
    source(hw,"Sim",'''public class Sim {
        public static long clock; public static String test;
        public static boolean injected;
        public static int currentMask;
        public static void delay(String phase){
            if(!injected && test.equals(phase)&&clock>=4268000000L){
                injected=true;clock+=phase.equals("loop")||phase.equals("display")?251000000:101000000;
            }
        }
    }''')
    source("com.qualcomm.hardware.lynx","LynxModule",f"import {hw}.Sim;"+'''public class LynxModule {
        public enum BulkCachingMode { OFF,AUTO,MANUAL }
        public BulkCachingMode mode=BulkCachingMode.AUTO;
        public int snapshots,clears;
        public BulkCachingMode getBulkCachingMode(){return mode;}
        public void setBulkCachingMode(BulkCachingMode m){mode=m;}
        public int getModuleAddress(){return 1;}
        public void clearBulkCache(){clears++;}
        public LynxModule getBulkData(){
            if(mode!=BulkCachingMode.MANUAL)throw new AssertionError("cache not acquired");
            snapshots++;Sim.delay("bulk");Sim.currentMask=0;
            if(Sim.test.equals("paced"))Sim.clock+=4000000;
            return this;
        }
        public boolean isFake(){return Sim.test.equals("fake")&&snapshots>=5;}
    }''')
    source(nav,"CurrentUnit","public enum CurrentUnit { AMPS }")
    source(nav,"DistanceUnit","public enum DistanceUnit { INCH }")
    source(internal,"AppUtil",'public class AppUtil {public static java.io.File ROBOT_DATA_DIR=new java.io.File("data");}')
    source(hw,"DcMotorSimple","public class DcMotorSimple { public enum Direction { FORWARD, REVERSE } }")
    source(hw,"DcMotor",'''public class DcMotor extends DcMotorSimple {
        public enum RunMode { RUN_TO_POSITION,STOP_AND_RESET_ENCODER,RUN_WITHOUT_ENCODER }
        public enum ZeroPowerBehavior { FLOAT }
    }''')
    source(hw,"DcMotorEx",f"import {nav}.*;"+'''public class DcMotorEx extends DcMotor {
        int id; double power; Direction dir=Direction.FORWARD;
        public DcMotorEx(int id){this.id=id;}
        public Object getController(){return Sim.class;}
        public int getPortNumber(){return id;}
        public double getPower(){return power;}
        public void setPower(double v){
            if(v>0&&Sim.currentMask!=127)throw new AssertionError("write without seven fresh currents");
            power=v;if(id==0&&v>0)Sim.delay("write");
            if(id==1&&v>0&&Sim.test.equals("slowOn"))Sim.clock+=101000000;
            if(Sim.test.equals("paced"))Sim.clock+=id==1?8000000:4000000;
        }
        public double getVelocity(){
            if(id!=0||power==0)return 0;
            Sim.delay("read");
            return (Sim.test.equals("speed")?2355:2250)*28./60;
        }
        public int getCurrentPosition(){return 0;}
        public int reads;
        public double getCurrent(CurrentUnit u){
            reads++;
            Sim.currentMask|=1<<id;
            if(Sim.test.equals("paced"))Sim.clock+=3000000;
            if(id==3)Sim.delay("aux");
            if(id==4&&Sim.test.equals("wheel"))return 3;
            if(Sim.test.equals("sum"))return 2;
            if(id==0&&Sim.test.equals("sustained"))return 6;
            return id==0&&Sim.test.endsWith("amps")?7.5:.1;
        }
        public RunMode getMode(){return RunMode.RUN_WITHOUT_ENCODER;}
        public void setMode(RunMode m){}
        public void setDirection(Direction d){dir=d;}
        public Direction getDirection(){return dir;}
        public void setZeroPowerBehavior(ZeroPowerBehavior z){}
        public ZeroPowerBehavior getZeroPowerBehavior(){return ZeroPowerBehavior.FLOAT;}
    }''')
    source(hw,"VoltageSensor","public class VoltageSensor {public double getVoltage(){return 13;}}")
    source(hw,"DistanceSensor",f"import {nav}.*;public interface DistanceSensor {{double getDistance(DistanceUnit u);}}")
    source("android.content","SharedPreferences",'''public class SharedPreferences {
        public static int cap=1000;
        public int getInt(String key,int fallback){return cap;}
        public SharedPreferences edit(){return this;}
        public SharedPreferences putInt(String key,int v){cap=v;return this;}
        public boolean commit(){return true;}
    }''')
    source(hw,"HardwareMap",'''import java.util.*;
    import com.qualcomm.hardware.lynx.LynxModule;
    public class HardwareMap {
        public LynxModule hub=new LynxModule(),second=new LynxModule();
        public <T> List<T> getAll(Class<T> c){return Arrays.asList(c.cast(hub),c.cast(second));}
        public HardwareMap appContext=this;
        public android.content.SharedPreferences getSharedPreferences(String name,int mode){return new android.content.SharedPreferences();}
        public List<VoltageSensor> voltageSensor=Arrays.asList(new VoltageSensor());
        public Map<String,DcMotorEx> motors=new LinkedHashMap<>();
        public <T> T get(Class<T> c,String n){return c.cast(motors.computeIfAbsent(n,k->new DcMotorEx(motors.size())));}
        public <T> T tryGet(Class<T> c,String n){return get(c,n);}
    }''')
    source(team+".advanced","AdvancedSettings",f"import {hw}.*;"+'''public class AdvancedSettings {
        static int WHEEL_TICKS_PER_REV=28,MAX_WHEEL_RPM=3000;
        static String FLYWHEEL_MOTOR="fly",STAGED_BALL_SENSOR="";
        static double STAGED_BALL_DISTANCE=1.5;
        static DcMotorSimple.Direction FLYWHEEL_DIRECTION=DcMotorSimple.Direction.REVERSE;
    }''')
    source(op,"TeleOp","public @interface TeleOp { String name(); String group(); }")
    source(op,"LinearOpMode",f"import {hw}.*;"+'''public class LinearOpMode {
        public HardwareMap hardwareMap=new HardwareMap();
        public LinearOpMode gamepad1=this,telemetry=this;
        public boolean right_bumper,back,a,x,b,dpad_up,dpad_down,dpad_left,dpad_right,left_bumper;
        public boolean opModeIsActive(){return Sim.clock<30000000000L;}
        public boolean isStarted(){return true;}
        public boolean isStopRequested(){return !opModeIsActive();}
        public void waitForStart(){} public void runOpMode(){}
        public void addData(String key,Object... val){} public void addLine(String s){} public void update(){Sim.delay("display");}
        public void sleep(long ms){
            Sim.clock+=ms*1000000;Sim.delay("loop");
            double t=Sim.clock*1e-9;
            if(Sim.test.startsWith("ui")){
                dpad_up=t>.1&&t<.2;
                right_bumper=(t>.9&&t<1.1)||(t>6&&t<6.2);
                a=t>2&&t<3;
                back=t>4&&t<4.3;
                x=t>5&&t<5.1;
                b=t>5.4&&t<5.5;
            }else{
                back=Sim.test.equals("back")&&t>=4;
                right_bumper=Sim.test.equals("rb")&&t>=4;
                a=(Sim.test.equals("feed")||Sim.test.equals("paced")||Sim.test.equals("slowOn"))&&t>2&&t<6;
                if(Sim.test.equals("multi")){
                    a=(t>2&&t<2.5)||(t>5&&t<5.5);
                    x=t>3&&t<3.15||t>6&&t<6.15||t>6.3&&t<6.45;
                }
            }
        }
    }''')
    source("","Run",f"import {team}.*;import {team}.advanced.*;import {hw}.*;import {op}.*;"+'''
    public class Run {
        static void check(String test,HomeWatch.End end){
            Sim.clock=0;Sim.test=test;Sim.injected=false;
            LinearOpMode op=new LinearOpMode();
            HomeShotRoutine.Result r=HomeShotRoutine.run(op,1,1000,60,true,0);
            if(r.end!=end||r.powered>20.5)throw new AssertionError(test+" "+r.status);
            if((test.equals("feed")||test.equals("paced"))&&(r.acknowledged!=1||r.lastPulseMs>1008||r.lastPulseMs<990))throw new AssertionError(r.lastPulseMs);
            if(test.equals("multi")&&(r.acknowledged!=2||r.exits!=3))throw new AssertionError("observations");
            if(test.equals("paced"))System.out.println("Simulated transfer ms "+r.lastPulseMs);
            for(com.qualcomm.hardware.lynx.LynxModule h:op.hardwareMap.getAll(com.qualcomm.hardware.lynx.LynxModule.class)){
                if(!h.mode.name().equals("AUTO")||h.clears==0||h.snapshots<2)throw new AssertionError("restore");
                if(test.equals("paced"))for(DcMotorEx m:op.hardwareMap.motors.values())
                    // Setup and an optional terminal snapshot can end before any ADC reads.
                    if(m.reads!=h.snapshots-1&&m.reads!=h.snapshots-2)throw new AssertionError("skipped current");
            }
            for(DcMotorEx m:op.hardwareMap.motors.values())if(m.getPower()!=0)throw new AssertionError();
            System.out.println(test+" "+r.status);
        }
        static void capSweep(){
            double min=1000,max=-1000;
            for(int ms=50;ms<=3000;ms+=50){
                Sim.clock=0;Sim.test="paced";
                LinearOpMode op=new LinearOpMode();
                HomeShotRoutine.Result r=HomeShotRoutine.run(op,1,ms,60,true,0);
                double error=r.lastPulseMs-ms;
                if(r.end!=HomeWatch.End.TIME_LIMIT||r.acknowledged!=1||!Double.isFinite(error)||Math.abs(error)>10)
                    throw new AssertionError("cap "+ms+" error "+error+" "+r.status);
                min=Math.min(min,error);max=Math.max(max,error);
            }
            System.out.println("60 synthetic cap errors min/max ms "+min+" / "+max);
        }
        public static void main(String[] args){
            check("slowOn",HomeWatch.End.TIMING_FAULT);
            check("bulk",HomeWatch.End.TIMING_FAULT);
            check("fake",HomeWatch.End.IO_FAULT);
            check("aux",HomeWatch.End.TIMING_FAULT);
            check("wheel",HomeWatch.End.ELECTRICAL_FAULT);
            check("sum",HomeWatch.End.ELECTRICAL_FAULT);
            check("sustained",HomeWatch.End.ELECTRICAL_FAULT);
            check("multi",HomeWatch.End.COMPLETE);
            check("paced",HomeWatch.End.TIME_LIMIT);
            check("read",HomeWatch.End.TIMING_FAULT);
            check("write",HomeWatch.End.TIMING_FAULT);
            check("loop",HomeWatch.End.TIMING_FAULT);
            check("display",HomeWatch.End.TIMING_FAULT);
            check("speed",HomeWatch.End.MOTOR_FAULT);
            check("amps",HomeWatch.End.ELECTRICAL_FAULT);
            check("back",HomeWatch.End.OPERATOR);
            check("rb",HomeWatch.End.OPERATOR);
            check("feed",HomeWatch.End.TIME_LIMIT);
            capSweep();
            Sim.clock=0;Sim.test="ui";new HomeShotLab().runOpMode();
            if(android.content.SharedPreferences.cap!=1050)throw new AssertionError("cap");
            Sim.clock=0;Sim.test="ui-amps";new HomeShotLab().runOpMode();
        }
    }''')
    subprocess.run([java/"javac","-encoding","UTF-8","-d",tmp,*tmp.rglob("*.java")],check=True)
    subprocess.run([java/"java","-cp",tmp,"Run"],cwd=tmp,check=True,timeout=20)
    observations=[]
    paced=[]
    for path in (tmp/"data").glob("*.csv"):
        with path.open(newline="") as f:
            rows=list(csv.DictReader(f))
        assert rows and all(None not in row and None not in row.values() and row["controller_version"]=="V10.3.9" for row in rows),path
        if path.name.endswith('-events.csv') and any(r['event']=='OBS_EXIT' for r in rows):
            assert [r['pulse'] for r in rows if r['event']=='OBS_EXIT']==['1','2','2']
            assert [r['mark_index'] for r in rows if r['event']=='OBS_EXIT']==['1','1','2']
            assert [r['pulse'] for r in rows if r['event']=='READY_AGAIN']==['1','2']
            assert all(float(r['recovery_s'])>=.5 for r in rows if r['event']=='READY_AGAIN')
        if path.name.endswith('-timing.csv') and any(float(r['bulk_ms'])>7 and float(r['bulk_ms'])<9 for r in rows):
            good=[r for r in rows if r['status']=='OK']
            assert len(good)>250
            assert all(abs(float(r['intake_current_ms'])-3)<1e-6 for r in good)
            paced.extend(1000*float(r['dt_s']) for r in good)
        if '-Mark-' in path.name:
            assert rows[0]['association']=='SESSION_ONLY' and rows[0]['pulse']==''
        if "Observation-" in path.name:
            observations.extend(rows)
        if "FTC_LAB_PARSER" in os.environ:
            import sys
            sys.path.insert(0,os.environ["FTC_LAB_PARSER"])
            import sync
            sync.ROOT=tmp
            meta,run=sync.describe(path,path.read_bytes())
            assert meta["version"]=="V10.3.9" and len(run["points"])==len(rows)
    assert len(observations)==3,observations
    assert sorted(r["shutdown"] for r in observations)==["ELECTRICAL_FAULT","OPERATOR","TIME_LIMIT"]
    assert sorted(r["outcome"] for r in observations)==["MIXED","UNRECORDED","UNRECORDED"],observations
    assert any(float(r["cooldown_s"])>1 for r in observations)
    print("Paced simulated mean interval ms",sum(paced)/len(paced))
    print("Validated",len(list((tmp/"data").glob("*.csv"))),"synthetic files, late X/B marks, restart and cooldown")
