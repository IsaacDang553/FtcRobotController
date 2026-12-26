package org.firstinspires.ftc.teamcode;

import java.io.*;
import java.util.*;
import java.util.zip.*;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

/** Guided preset queue and resumable counts. No hardware access or automatic motion. */
final class LabGuide {
    static final class Preset {
        final String mode; final int angle, power, sign, goal;
        int previous, current;
        Preset(String m,int a,int p,int s,int g){mode=m;angle=a;power=p;sign=s;goal=g;}
        boolean matches(String m,int a,int p,int s){
            if(!mode.equals(m))return false;
            if(mode.equals("STATIONARY")||mode.equals("FLYWHEEL_ONLY"))return true;
            if(mode.equals("ROTATION_RAMP"))return sign==s;
            if(mode.equals("ROTATION_PULSE"))return sign==s&&power==p;
            if(mode.equals("TRANSLATION_RAMP"))return angle==a;
            return angle==a&&power==p&&(!mode.equals("COUPLED_PULSE")||sign==s);
        }
        int count(boolean history){return current+(history?previous:0);}
    }
    final List<Preset> presets=new ArrayList<>();
    final Set<String> seen=new HashSet<>();
    final File dir;
    boolean history=true;
    int imported, unreadable, index;
    LabGuide(File d){dir=d;
        add("STATIONARY",0,20,1,3);
        for(int a=0;a<360;a+=45)add("TRANSLATION_RAMP",a,20,1,3);
        for(int a:new int[]{0,90})for(int p:new int[]{14,20,26,32})add("TRANSLATION_PULSE",a,p,1,3);
        for(int s:new int[]{1,-1})add("ROTATION_RAMP",0,20,s,3);
        for(int s:new int[]{1,-1})for(int p:new int[]{14,20,26,32})add("ROTATION_PULSE",0,p,s,3);
        for(int a:new int[]{0,90})add("ENDPOINT_12IN",a,32,1,3);
        for(int a:new int[]{0,90})for(int s:new int[]{1,-1})add("COUPLED_PULSE",a,26,s,1);
        add("FLYWHEEL_ONLY",0,20,1,3);add("FLYWHEEL_AND_DRIVE",0,26,1,3);
    }
    LabGuide(){this(AppUtil.ROBOT_DATA_DIR);}
    private void add(String m,int a,int p,int s,int g){presets.add(new Preset(m,a,p,s,g));}
    Preset selected(){return presets.get(index);}
    int total(){int n=0;for(Preset p:presets)n+=p.goal;return n;}
    int done(){int n=0;for(Preset p:presets)n+=Math.min(p.goal,p.count(history));return n;}
    void step(int delta){index=Math.floorMod(index+delta,presets.size());}
    void nextPending(){for(int offset=0;offset<presets.size();offset++){int j=(index+offset)%presets.size();Preset p=presets.get(j);if(p.count(history)<p.goal){index=j;return;}}}
    void firstPending(){index=0;nextPending();}
    static boolean usable(String m,String status){
        if(m.endsWith("_RAMP"))return status.equals("Breakaway detected");
        if(m.equals("ENDPOINT_12IN"))return status.startsWith("Controller complete:");
        if(m.equals("FLYWHEEL_AND_DRIVE"))return status.equals("Loaded pulse complete");
        if(m.equals("STATIONARY")||m.equals("FLYWHEEL_ONLY"))return status.equals("Duration reached");
        return (m.endsWith("_PULSE"))&&(status.equals("Duration reached")||status.equals("Travel cutoff")||status.equals("Rotation cutoff"));
    }
    // CSV quotes are handled, including doubled quotes and commas in status strings.
    static List<String> parse(String line){List<String> a=new ArrayList<>();StringBuilder b=new StringBuilder();boolean quoted=false;
        for(int i=0;i<line.length();i++){char c=line.charAt(i);if(c=='"'){if(quoted&&i+1<line.length()&&line.charAt(i+1)=='"'){b.append('"');i++;}else quoted=!quoted;}else if(c==','&&!quoted){a.add(b.toString());b.setLength(0);}else b.append(c);}if(quoted)throw new IllegalArgumentException("Incomplete quoted field");a.add(b.toString());return a;
    }
    boolean register(File file,boolean prior){
        if(!seen.add(file.getName()))return false;
        try(BufferedReader reader=new BufferedReader(new FileReader(file))){
            String header=reader.readLine();if(header==null)return false;
            List<String> h=parse(header);int m=h.indexOf("mode"),a=h.indexOf("angle_deg"),s=h.indexOf("turn_sign"),p=h.indexOf("selected_power"),e=h.indexOf("event"),st=h.indexOf("status"),x=h.indexOf("x_in"),y=h.indexOf("y_in"),yaw=h.indexOf("yaw_deg"),v=h.indexOf("volts"),rpm=h.indexOf("flywheel_rpm");
            if(Math.min(Math.min(Math.min(m,a),Math.min(s,p)),Math.min(Math.min(e,st),Math.min(Math.min(x,y),Math.min(yaw,v))))<0)return false;
            String line;List<String> last=null;int samples=0;double peakRpm=0;
            while((line=reader.readLine())!=null){if(line.trim().isEmpty())continue;List<String> row=parse(line);if(row.size()!=h.size())return false;last=row;samples++;if(rpm>=0&&!row.get(rpm).isEmpty())peakRpm=Math.max(peakRpm,Double.parseDouble(row.get(rpm)));}
            if(last==null||samples<3||!last.get(e).equals("final"))return false;
            String mode=last.get(m),status=last.get(st);
            if(!usable(mode,status))return false;
            for(int k:new int[]{x,y,yaw,v})if(!Double.isFinite(Double.parseDouble(last.get(k))))return false;
            if(mode.equals("FLYWHEEL_ONLY")&&peakRpm<.95*2250)return false;
            int angle=(int)Math.round(Double.parseDouble(last.get(a))),power=(int)Math.round(100*Double.parseDouble(last.get(p))),sign=Integer.parseInt(last.get(s));
            for(Preset pr:presets)if(pr.matches(mode,angle,power,sign)){if(prior){pr.previous++;imported++;}else pr.current++;return true;}
            return false;
        }catch(IOException|RuntimeException ex){unreadable++;return false;}
    }
    void load(){File[] files=dir.listFiles((d,n)->n.startsWith("RobotLab-")&&n.endsWith(".csv"));if(files!=null)for(File f:files)register(f,true);firstPending();}
    File export()throws IOException{
        if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("Cannot create data directory");
        File[] files=dir.listFiles((d,n)->n.endsWith(".csv")&&(n.startsWith("RobotLab-")||n.startsWith("CameraLab-")||n.startsWith("FlywheelLab-")||n.startsWith("PoseCal-")||n.startsWith("FlywheelID-")));
        if(files==null||files.length==0)throw new IOException("No lab CSVs found");
        File out=File.createTempFile("LabExport-",".zip",dir);boolean success=false;
        try {try(ZipOutputStream z=new ZipOutputStream(new BufferedOutputStream(new FileOutputStream(out)))){byte[] b=new byte[16384];for(File f:files){z.putNextEntry(new ZipEntry(f.getName()));try(InputStream in=new BufferedInputStream(new FileInputStream(f))){int n;while((n=in.read(b))!=-1)z.write(b,0,n);}z.closeEntry();}}success=true;return out;}finally{if(!success)out.delete();}
    }
}
