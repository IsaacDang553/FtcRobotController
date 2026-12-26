package org.firstinspires.ftc.teamcode.lab;

import org.firstinspires.ftc.teamcode.advanced.HomeLabVoltageController;
import org.firstinspires.ftc.teamcode.advanced.HomeWatch;
import org.firstinspires.ftc.teamcode.lab.LabRecord.Row;
import static java.lang.Math.*;

/** Synchronous single-trial runner. All experiment selection happens while stopped. */
public final class LabRunner {
    public interface Port {
        double now();
        boolean held();
        void sleep(long ms);
        void read(Row row,Runnable check);
        void write(Row row,Runnable check);
        void off();
        void display(Row row,double remaining);
    }
    private final LabPlan plan;
    private final LabRecord data;
    private final Port port;
    private final HomeLabVoltageController pi=new HomeLabVoltageController();
    private final ShadowBank shadows=new ShadowBank();
    private double start,last,high=Double.NaN,steady=Double.NaN,filtered,duty;
    private double first=Double.NaN,cut=Double.NaN,displayed=-1;
    private Row row,previous;
    private boolean ran;
    private final Runnable checkpoint=()->check(row.phase);
    private static final class Halt extends RuntimeException{
        final String code;
        Halt(String code,String detail){super(detail);this.code=code;}
    }
    public LabRunner(LabRecord record,Port port){this.plan=record.plan;this.data=record;this.port=port;}
    private static void require(boolean ok,String code,String msg){if(!ok)throw new Halt(code,msg);}
    private void check(String phase){
        row.phase=phase;
        double now=port.now(),t=now-start,age=now-last;
        row.age_ms=age*1000;
        HomeWatch.End end=HomeWatch.check(t,row.dt_s,age,!port.held());
        if(end!=null)throw new Halt(end.name(),phase);
        if(t>=plan.seconds&&Double.isNaN(cut))throw new Halt(Double.isNaN(first)?"TIMING_FAULT":"COMPLETE","Bounded duration reached");
    }
    private void validate(){
        String electrical="ELECTRICAL_FAULT";
        if(row.flywheel_a>=6){if(Double.isNaN(high))high=row.t_s;}else high=Double.NaN;
        String message=HomeWatch.electrical(row.volts,row.flywheel_a,row.transfer_a,row.sum_motor_a,row.t_s-high);
        if(message!=null)throw new Halt(electrical,message);
        require(row.fl_amps>=0&&row.fl_amps<3&&row.bl_amps>=0&&row.bl_amps<3&&
                row.br_amps>=0&&row.br_amps<3&&row.fr_amps>=0&&row.fr_amps<3,electrical,"Drive current invalid or >=3 A");
        require(row.rpm>=-100&&row.rpm<2350,"MOTOR_FAULT","Invalid RPM or overspeed");
        require(abs(row.transfer_ticks_s)<=50&&row.prior_transfer_power==0,"MOTOR_FAULT","Transfer moved");
        require(abs(row.prior_flywheel_duty-duty)<=.01,"MOTOR_FAULT","Flywheel command mismatch");
        require(!(row.t_s>2&&duty>.30&&row.rpm<100),"MOTOR_FAULT","No speed response");
        if(!plan.spin()){
            require(row.rpm==0&&row.prior_flywheel_duty==0,"MOTOR_FAULT","Idle flywheel moved");
            double rad=toRadians(plan.angle);
            double cross=row.y_in*cos(rad)-row.x_in*sin(rad),along=row.x_in*cos(rad)+row.y_in*sin(rad);
            require(hypot(row.x_in,row.y_in)<8&&abs(row.yaw_deg)<(plan.suite==1?8:25),
                    "BOUNDARY_FAULT","Pose limit or invalid pose");
            require(along>=-.5&&abs(cross)<=2.5,"BOUNDARY_FAULT","Off course");
            if(plan.ramp()&&along>=.2&&Double.isNaN(cut))throw new Halt("COMPLETE","Breakaway detected");
        }
    }
    private void spin(){
        row.target_rpm=2250;
        filtered+=(max(0,row.rpm)-filtered)*(1-exp(-row.dt_s/.12));
        row.filtered_rpm=filtered;
        if(abs(row.rpm-2250)<=100&&abs(filtered-2250)<=60){
            if(Double.isNaN(steady))steady=row.t_s;
        }else steady=Double.NaN;
        row.ready=row.t_s-steady>=.5?1:0;
        row.applied_v=row.volts*row.prior_flywheel_duty;
        row.flywheel_duty=pi.update(row.rpm,filtered,row.volts,row.dt_s);
        // The duty is already final. Observers receive only primitive copies.
        double begin=port.now();
        shadows.observe(row.t_s,row.rpm,row.applied_v);
        row.observer_us=(port.now()-begin)*1e6;
        row.predicted_rpm=shadows.predicted;
        row.single_predicted_rpm=shadows.singlePrediction;
        row.split_predicted_rpm=shadows.splitPrediction;
        row.slow_rpm=shadows.slow;row.fast_rpm=shadows.fast;row.predictive_sd=shadows.sd;
    }
    private void move(){
        double p=plan.ramp()?min(.14,.08+.02*floor(row.t_s/.35)):plan.magnitude;
        double a=toRadians(plan.angle);
        row.cmd_x=p*cos(a);row.cmd_y=p*sin(a);row.cmd_turn=plan.turn;
        row.saturation=0;
        require(abs(row.cmd_x)+abs(row.cmd_y)+abs(row.cmd_turn)<=.320001,"CONFIG_FAULT","Mixed command bound");
        // Offline reference channels, never a feedback signal. Unsupported directions extrapolate.
        double u=row.t_s;
        double forward=copySign(74.43514*max(0,abs(row.cmd_x)*row.volts/13-.098561),row.cmd_x)*(1-exp(-max(0,u-.09427)/.108));
        double left=copySign(66.26479*max(0,abs(row.cmd_y)-.114637),row.cmd_y)*(1-exp(-max(0,u-.09338)/.10254));
        double turn=(plan.turn>0?288.6446:271.3947)*plan.turn*(1-exp(-max(0,u-.087)/.034));
        row.predicted_vx_ips=forward;row.predicted_vy_ips=left;row.predicted_omega_dps=turn;
        double h=toRadians(previous==null?0:previous.ref_yaw_deg);
        row.ref_x_in=(previous==null?0:previous.ref_x_in)+(forward*cos(h)-left*sin(h))*row.dt_s;
        row.ref_y_in=(previous==null?0:previous.ref_y_in)+(forward*sin(h)+left*cos(h))*row.dt_s;
        row.ref_yaw_deg=toDegrees(h)+turn*row.dt_s;
    }
    private void loop(){
        start=last=port.now();
        while(true){
            require(port.held(),"OPERATOR","RB released / BACK / STOP");
            double until=plan.seconds-(port.now()-start);
            if(until<=0)throw new Halt("COMPLETE","Bounded duration reached");
            long wait=(long)ceil(1000*max(0,min(until,min(.045,.065-(port.now()-last)))));
            if(wait>0)port.sleep(wait);
            double t=port.now();
            require(data.size<data.rows.length,"LOG_FAULT","Frame capacity");
            row=data.rows[data.size++];
            row.t_s=t-start;row.dt_s=t-last;last=t;
            check("wake");
            port.read(row,checkpoint);row.read_ms=(port.now()-t)*1000;
            validate();check("after reads");
            row.transfer_power=0;row.flywheel_duty=0;
            if(plan.spin())spin();else move();
            check("before write");
            double mark=port.now();
            if(Double.isNaN(first))first=mark;
            port.write(row,checkpoint);duty=row.flywheel_duty;
            row.write_ms=(port.now()-mark)*1000;
            check("after write");
            mark=port.now();
            row.phase="active";row.complete=true;previous=row;
            row.elapsed_s=mark-start;
            row.log_us=(port.now()-mark)*1e6;
            if(t-displayed>=.25){
                port.display(row,max(0,plan.seconds-row.elapsed_s));displayed=t;
                row.telemetry_ms=(port.now()-mark)*1000;
            }
            row.cycle_ms=(port.now()-t)*1000;
            require(row.cycle_ms<=250,"TIMING_FAULT","Display or cycle >250 ms");
        }
    }
    public void run(LabPlan.Gate gate){
        if(ran||!plan.available()||gate.state!=LabPlan.Gate.State.RUNNING)throw new IllegalStateException("Not authorized");
        ran=true;
        try{loop();}
        catch(Halt stop){
            data.shutdown=stop.code;data.detail=stop.getMessage();
            data.fault=!(stop.code.equals("COMPLETE")||stop.code.equals("OPERATOR"));
        }catch(RuntimeException e){data.shutdown="IO_FAULT";data.detail=e.toString();}
        finally{
            try{port.off();cut=port.now();}
            catch(RuntimeException e){data.fault=true;data.shutdown="CLEANUP_FAULT";data.detail=e.toString();}
            data.powered=Double.isNaN(first)?0:cut-first;
            if(!plan.spin()&&!data.fault&&data.shutdown.equals("COMPLETE")&&port.held()){
                try{
                    while(port.held()&&port.now()-cut<.65&&data.size<data.rows.length){
                        port.sleep(40);
                        if(!port.held())break;
                        row=data.rows[data.size++];
                        double t=port.now();row.t_s=t-start;row.dt_s=t-last;last=t;
                        port.read(row,checkpoint);row.read_ms=(port.now()-t)*1000;
                        validate();check("settle");
                        row.cmd_x=row.cmd_y=row.cmd_turn=row.flywheel_duty=row.transfer_power=0;
                        row.complete=true;
                    }
                }catch(Halt h){
                    if(!h.code.equals("OPERATOR")){data.fault=true;data.shutdown=h.code;data.detail=h.getMessage();}
                }catch(RuntimeException e){data.fault=true;data.shutdown="IO_FAULT";data.detail=e.toString();}
            }
            data.elapsed=port.now()-start;
            gate.finish(data.fault);
        }
    }
}
