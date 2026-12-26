import org.firstinspires.ftc.teamcode.advanced.HomeWatch;
import org.firstinspires.ftc.teamcode.advanced.HomeWatch.End;
import org.firstinspires.ftc.teamcode.advanced.HomeShotInput;

public class HomeWatchCheck {
    static int checks;
    static void expect(boolean ok){if(!ok)throw new AssertionError("case "+checks);checks++;}
    public static void main(String[] args){
        for(double t:new double[]{4.268,4.916,20.499,20.5,20.501}){
            for(int i=0;i<=300;i++){
                double delay=i/1000.;
                End end=HomeWatch.check(t,.05,delay,false);
                expect(end==(i>100?End.TIMING_FAULT:t>=20.5?End.TIME_LIMIT:null));
                expect(HomeWatch.check(t,delay,0,true)==(i==0||i>250?End.TIMING_FAULT:End.OPERATOR));
            }
        }
        expect(HomeWatch.check(20.5,.25,.1,false)==End.TIME_LIMIT);
        expect(HomeWatch.check(2,.01,Double.NaN,false)==End.TIMING_FAULT);
        expect(HomeWatch.check(2,Double.NaN,0,false)==End.TIMING_FAULT);
        for(End end:End.values())expect(end.fault()==end.name().endsWith("_FAULT"));
        expect(HomeWatch.electrical(11.5,6,1,9.99,.249)==null);
        expect(HomeWatch.electrical(16,6,1,9.99,.25)!=null);
        expect(HomeWatch.electrical(11.499,1,0,1,0)!=null);
        expect(HomeWatch.electrical(16.01,1,0,1,0)!=null);
        expect(HomeWatch.electrical(12,7.5,0,7.5,0)!=null);
        expect(HomeWatch.electrical(12,4,6,10,0)!=null);
        expect(HomeWatch.electrical(12,4,Double.NaN,5,0)!=null);
        expect(HomeWatch.outcome(0,0).equals("UNRECORDED"));
        expect(HomeWatch.outcome(0,1).equals("NO_EXIT"));
        expect(HomeWatch.outcome(1,0).equals("EXIT"));
        expect(HomeWatch.outcome(1,1).equals("MIXED"));
        for(int cap=-50;cap<=3100;cap++){
            expect(HomeWatch.storedCap(cap)==(cap>=50&&cap<=3000&&cap%50==0?cap:1000));
            expect(HomeShotInput.validCap(HomeShotInput.adjust(cap,250)));
        }
        System.out.println(checks+" timing, shutdown, electrical and input checks passed");
    }
}
