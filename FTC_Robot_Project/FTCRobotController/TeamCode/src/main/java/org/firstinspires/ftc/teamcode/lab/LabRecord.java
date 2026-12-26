package org.firstinspires.ftc.teamcode.lab;

import java.io.*;
import java.util.UUID;
import java.nio.charset.StandardCharsets;

/** Bounded numeric frames. No string formatting or filesystem writes while running. */
public final class LabRecord {
    public static final class Row {
        public double t_s=Double.NaN;
        public double dt_s=Double.NaN;
        public double age_ms=Double.NaN;
        public double volts=Double.NaN;
        public double flywheel_a=Double.NaN;
        public double transfer_a=Double.NaN;
        public double sum_motor_a=Double.NaN;
        public double fl_amps=Double.NaN;
        public double bl_amps=Double.NaN;
        public double br_amps=Double.NaN;
        public double fr_amps=Double.NaN;
        public double flywheel_ticks=Double.NaN;
        public double transfer_ticks=Double.NaN;
        public double prior_flywheel_duty=Double.NaN;
        public double flywheel_duty=Double.NaN;
        public double applied_v=Double.NaN;
        public double target_rpm=Double.NaN;
        public double rpm=Double.NaN;
        public double filtered_rpm=Double.NaN;
        public double ready=Double.NaN;
        public double predicted_rpm=Double.NaN;
        public double single_predicted_rpm=Double.NaN;
        public double split_predicted_rpm=Double.NaN;
        public double slow_rpm=Double.NaN;
        public double fast_rpm=Double.NaN;
        public double predictive_sd=Double.NaN;
        public double observer_us=Double.NaN;
        public double log_us=Double.NaN;
        public double x_in=Double.NaN;
        public double y_in=Double.NaN;
        public double yaw_deg=Double.NaN;
        public double vx_ips=Double.NaN;
        public double vy_ips=Double.NaN;
        public double omega_dps=Double.NaN;
        public double cmd_x=Double.NaN;
        public double cmd_y=Double.NaN;
        public double cmd_turn=Double.NaN;
        public double ref_x_in=Double.NaN;
        public double ref_y_in=Double.NaN;
        public double ref_yaw_deg=Double.NaN;
        public double saturation=Double.NaN;
        public double intake_a=Double.NaN;
        public double transfer_ticks_s=Double.NaN;
        public double fl_ticks=Double.NaN;
        public double bl_ticks=Double.NaN;
        public double br_ticks=Double.NaN;
        public double fr_ticks=Double.NaN;
        public double fl_ticks_s=Double.NaN;
        public double bl_ticks_s=Double.NaN;
        public double br_ticks_s=Double.NaN;
        public double fr_ticks_s=Double.NaN;
        public double fl_power=Double.NaN;
        public double bl_power=Double.NaN;
        public double br_power=Double.NaN;
        public double fr_power=Double.NaN;
        public double read_ms=Double.NaN;
        public double write_ms=Double.NaN;
        public double telemetry_ms=Double.NaN;
        public double cycle_ms=Double.NaN;
        public double accel_ips2=Double.NaN;
        public double jerk_ips3=Double.NaN;
        public double predicted_vx_ips=Double.NaN;
        public double predicted_vy_ips=Double.NaN;
        public double predicted_omega_dps=Double.NaN;
        public double prior_transfer_power=Double.NaN;
        public double transfer_power=Double.NaN;
        public double elapsed_s=Double.NaN;
        public double staged_distance_in=Double.NaN;
        public String phase="wake";
        public boolean complete;
        void write(BufferedWriter out)throws IOException{
            cell(out,t_s);
            cell(out,dt_s);
            cell(out,age_ms);
            cell(out,volts);
            cell(out,flywheel_a);
            cell(out,transfer_a);
            cell(out,sum_motor_a);
            cell(out,fl_amps);
            cell(out,bl_amps);
            cell(out,br_amps);
            cell(out,fr_amps);
            cell(out,flywheel_ticks);
            cell(out,transfer_ticks);
            cell(out,prior_flywheel_duty);
            cell(out,flywheel_duty);
            cell(out,applied_v);
            cell(out,target_rpm);
            cell(out,rpm);
            cell(out,filtered_rpm);
            cell(out,ready);
            cell(out,predicted_rpm);
            cell(out,single_predicted_rpm);
            cell(out,split_predicted_rpm);
            cell(out,slow_rpm);
            cell(out,fast_rpm);
            cell(out,predictive_sd);
            cell(out,observer_us);
            cell(out,log_us);
            cell(out,x_in);
            cell(out,y_in);
            cell(out,yaw_deg);
            cell(out,vx_ips);
            cell(out,vy_ips);
            cell(out,omega_dps);
            cell(out,cmd_x);
            cell(out,cmd_y);
            cell(out,cmd_turn);
            cell(out,ref_x_in);
            cell(out,ref_y_in);
            cell(out,ref_yaw_deg);
            cell(out,saturation);
            cell(out,intake_a);
            cell(out,transfer_ticks_s);
            cell(out,fl_ticks);
            cell(out,bl_ticks);
            cell(out,br_ticks);
            cell(out,fr_ticks);
            cell(out,fl_ticks_s);
            cell(out,bl_ticks_s);
            cell(out,br_ticks_s);
            cell(out,fr_ticks_s);
            cell(out,fl_power);
            cell(out,bl_power);
            cell(out,br_power);
            cell(out,fr_power);
            cell(out,read_ms);
            cell(out,write_ms);
            cell(out,telemetry_ms);
            cell(out,cycle_ms);
            cell(out,accel_ips2);
            cell(out,jerk_ips3);
            cell(out,predicted_vx_ips);
            cell(out,predicted_vy_ips);
            cell(out,predicted_omega_dps);
            cell(out,prior_transfer_power);
            cell(out,transfer_power);
            cell(out,elapsed_s);
            cell(out,staged_distance_in);
        }
        private static void cell(BufferedWriter out,double v)throws IOException{
            out.write(',');
            if(Double.isFinite(v))out.write(Double.toString(v));
        }
    }
    public final Row[] rows=new Row[512];
    public int size;
    public final LabPlan plan;
    private final String id=UUID.randomUUID().toString();
    private final long epoch=System.currentTimeMillis();
    private final double cooldown;
    public String shutdown="INCOMPLETE",detail="setup";
    public double powered=Double.NaN,elapsed;
    public boolean fault=true;
    private File partial,destination;
    public LabRecord(LabPlan p,double cooldown){
        plan=p;this.cooldown=cooldown;
        for(int i=0;i<rows.length;i++)rows[i]=new Row();
    }
    public void prepare(File dir)throws IOException{
        if(!dir.isDirectory()&&!dir.mkdirs())throw new IOException("No data directory");
        destination=new File(dir,"UnifiedLab-"+id+".csv");
        partial=new File(dir,".UnifiedLab-"+id+".part");
        if(destination.exists()||!partial.createNewFile())throw new IOException("Cannot reserve trial log");
    }
    private static String clean(String s){return s.replace(',',' ').replace('\n',' ').replace('\r',' ').replace('"',' ');}
    public String publish(String revision)throws IOException{
        String prefix="UL1,"+LabPlan.SUITES[plan.suite]+"-"+(plan.index+1)+","+id+","+LabPlan.SUITES[plan.suite]+
                ",CoreHex-1039,V10.3.15,"+revision+","+(plan.spin()?"V10.3.9":"RobotLab")+",local-10312,CoreHex-1039,"+epoch+",";
        try(FileOutputStream file=new FileOutputStream(partial);
            BufferedWriter out=new BufferedWriter(new OutputStreamWriter(file,StandardCharsets.UTF_8))){
            out.write("schema_version,experiment_id,trial_id,suite,hardware_id,software_version,git_commit,controller_version,model_version,calibration_version,epoch_ms,event,status,shutdown,phase,preset,cooldown_s,operator_confirmed,powered_s,censored,t_s,dt_s,age_ms,volts,flywheel_a,transfer_a,sum_motor_a,fl_amps,bl_amps,br_amps,fr_amps,flywheel_ticks,transfer_ticks,prior_flywheel_duty,flywheel_duty,applied_v,target_rpm,rpm,filtered_rpm,ready,predicted_rpm,single_predicted_rpm,split_predicted_rpm,slow_rpm,fast_rpm,predictive_sd,observer_us,log_us,x_in,y_in,yaw_deg,vx_ips,vy_ips,omega_dps,cmd_x,cmd_y,cmd_turn,ref_x_in,ref_y_in,ref_yaw_deg,saturation,intake_a,transfer_ticks_s,fl_ticks,bl_ticks,br_ticks,fr_ticks,fl_ticks_s,bl_ticks_s,br_ticks_s,fr_ticks_s,fl_power,bl_power,br_power,fr_power,read_ms,write_ms,telemetry_ms,cycle_ms,accel_ips2,jerk_ips3,predicted_vx_ips,predicted_vy_ips,predicted_omega_dps,prior_transfer_power,transfer_power,elapsed_s,staged_distance_in\n");
            for(int i=0;i<=size;i++){
                boolean end=i==size;
                Row r=end?new Row():rows[i];
                if(end){r.t_s=elapsed;r.phase="off";}
                out.write(prefix+(end?"end,"+clean(detail)+","+shutdown:r.complete?"sample,OK,":"partial,INCOMPLETE,")+
                        ","+clean(r.phase)+","+clean(plan.name)+","+(Double.isFinite(cooldown)?Double.toString(cooldown):"")+
                        ",true,"+(end&&Double.isFinite(powered)?Double.toString(powered):"")+","+
                        (end?Boolean.toString(!shutdown.equals("COMPLETE")):""));
                r.write(out);out.newLine();
            }
            out.flush();file.getFD().sync();
        }
        if(destination.exists()||!partial.renameTo(destination))throw new IOException("Log publication failed");
        return destination.getName();
    }
}
