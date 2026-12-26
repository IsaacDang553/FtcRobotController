package org.firstinspires.ftc.teamcode;
import java.io.*;import java.nio.file.*;import java.util.zip.*;
public class LabGuideCheck {
 static int tests=0; static void check(boolean b){tests++;if(!b)throw new AssertionError("check "+tests);}
 static File make(File d,String n,String m,int a,double p,int sign,String status,String event,double rpm)throws Exception{
  File f=new File(d,"RobotLab-"+n+".csv");try(PrintWriter w=new PrintWriter(f)){w.println("mode,angle_deg,turn_sign,selected_power,event,status,x_in,y_in,yaw_deg,volts,flywheel_rpm");for(String e:new String[]{"baseline","cut",event})w.printf(java.util.Locale.US,"\"%s\",%d,%d,%.6f,\"%s\",\"%s\",0,0,0,12.0,%.1f%n",m,a,sign,p,e,status,rpm);}return f;}
 public static void main(String[] args)throws Exception{
  File d=Files.createTempDirectory("guide-check").toFile();
  LabGuide g=new LabGuide(d);check(g.total()==97);check(g.presets.size()==35);check(g.done()==0);
  for(int i=0;i<3;i++)make(d,"s"+i,"STATIONARY",45,.20,1,"Duration reached","final",0);
  for(int a=0;a<360;a+=45)for(int j=0;j<3;j++)make(d,"r"+a+"-"+j,"TRANSLATION_RAMP",a,.20,1,"Breakaway detected","final",0);
  make(d,"bad","TRANSLATION_PULSE",0,.14,1,"Abort: off course","final",0);
  make(d,"partial","TRANSLATION_PULSE",0,.14,1,"Duration reached","cut",0);
  g.load();check(g.imported==27);check(g.done()==27);check(g.selected().mode.equals("TRANSLATION_PULSE"));check(g.selected().angle==0);check(g.selected().power==14);
  File f=make(d,"p1","TRANSLATION_PULSE",0,.14,1,"Duration reached","final",0);check(g.register(f,false));check(!g.register(f,false));check(g.done()==28);g.nextPending();check(g.selected().power==14);
  check(g.register(make(d,"p2","TRANSLATION_PULSE",0,.14,1,"Travel cutoff","final",0),false));check(g.register(make(d,"p3","TRANSLATION_PULSE",0,.14,1,"Duration reached","final",0),false));g.nextPending();check(g.selected().power==20);
  g.history=false;g.firstPending();check(g.done()==3);check(g.selected().mode.equals("STATIONARY"));g.history=true;g.firstPending();check(g.done()==30);check(g.selected().power==20);
  check(!g.register(make(d,"f1","FLYWHEEL_ONLY",0,.20,1,"Duration reached","final",1000),false));check(g.register(make(d,"f2","FLYWHEEL_ONLY",0,.20,1,"Duration reached","final",2250),false));
  check(!g.register(make(d,"badrot","ROTATION_RAMP",0,.20,-1,"Duration reached","final",0),false));check(g.register(make(d,"rot","ROTATION_RAMP",45,.20,-1,"Breakaway detected","final",0),false));
  check(LabGuide.parse("a,\"hello, world\",\"quoted \"\"text\"\"\"").get(2).equals("quoted \"text\""));
  Files.write(new File(d,"CameraLab-test.csv").toPath(),"a,b\n1,2\n".getBytes());Files.write(new File(d,"FlywheelLab-test.csv").toPath(),"a,b\n1,2\n".getBytes());Files.write(new File(d,"PoseCal-test.csv").toPath(),"a,b\n1,2\n".getBytes());Files.write(new File(d,"FlywheelID-test.csv").toPath(),"a,b\n1,2\n".getBytes());File out=g.export();try(ZipFile z=new ZipFile(out)){check(z.getEntry("RobotLab-bad.csv")!=null);check(z.getEntry("CameraLab-test.csv")!=null);check(z.getEntry("FlywheelLab-test.csv")!=null);check(z.getEntry("PoseCal-test.csv")!=null);check(z.getEntry("FlywheelID-test.csv")!=null);check(z.getEntry(out.getName())==null);}
  check(f.exists());LabGuide resumed=new LabGuide(d);resumed.load();check(resumed.done()==32);check(resumed.selected().power==20);System.out.println(tests+" guide assertions passed");
 }
}
