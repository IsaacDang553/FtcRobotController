package org.firstinspires.ftc.teamcode.advanced;
public final class IntegrationCheck {
    static int checks;static void check(boolean b){checks++;if(!b)throw new AssertionError("Check "+checks);}
    public static void main(String[] args){
        for(int i=-100;i<=300;i++){double d=i/10.;check(ModelFlywheelSession.validDuration(d)==(d>0&&d<=20.5));}
        check(!ModelFlywheelSession.validDuration(Double.NaN));check(!ModelFlywheelSession.validDuration(Double.POSITIVE_INFINITY));
        for(int r=2100;r<=2400;r+=5)for(int f=2100;f<=2400;f+=5)for(int tol=30;tol<=60;tol+=10)check(ModelFlywheelSession.readyBand(r,f,tol)==(Math.abs(r-2250)<=100&&Math.abs(f-2250)<=tol));
        check(!ModelFlywheelSession.readyBand(Double.NaN,2250,60));check(!ModelFlywheelSession.readyBand(2250,Double.NaN,60));
        for(int k=0;k<3;k++){ShotDryRunPlanner p=new ShotDryRunPlanner(3,.25,10);ShotDryRunPlanner.State state=null;for(int i=0;i<=100;i++){double t=i*.1;boolean ready=k==0?(i>=10&&i<15||i>=35&&i<40||i>=60):k==1?false:i>=10;state=p.step(t,ready,k!=2||i<13);if(state==ShotDryRunPlanner.State.COMPLETE||state==ShotDryRunPlanner.State.ABORT)break;}check(state==(k==0?ShotDryRunPlanner.State.COMPLETE:ShotDryRunPlanner.State.ABORT));check(p.virtualCompleted()==(k==0?3:0));}
        ShotDryRunPlanner p=new ShotDryRunPlanner(3,.25,10);for(int i=0;i<=100;i++)p.step(i*.1,true,true);check(p.virtualCompleted()==1);check(p.step(11,true,true)==ShotDryRunPlanner.State.ABORT);
        p=new ShotDryRunPlanner(1,.25,10);check(p.step(9.9,true,true)==ShotDryRunPlanner.State.ABORT);check(p.virtualCompleted()==0);
        p=new ShotDryRunPlanner(1,.25,10);check(p.step(1,false,true)==ShotDryRunPlanner.State.WAIT_READY);check(p.step(.5,true,true)==ShotDryRunPlanner.State.ABORT);
        for(int i=0;i<2;i++)for(int k=-10;k<180;k++)for(double stick:new double[]{-1,-.5,-.49,0,1,Double.NaN})for(boolean rb:new boolean[]{false,true})check(ConcurrentLoadLab.driveCommand(i,k/10.,stick,rb)==(i==1&&rb&&stick<=-.5&&k>=20&&k<40?.2:0));
        System.out.println(checks+" integration readiness, duration, virtual-shot and V9.2 command checks passed");
    }
}
