package org.firstinspires.ftc.teamcode.advanced;

/** Pure checks shared by the live loop and deterministic timing simulations. */
public final class HomeWatch {
    private HomeWatch() {}
    public static final String VERSION="V10.3.9";
    public static final double SESSION=20.5, LOOP=.250, AGE=.100;
    public enum End { COMPLETE, TIME_LIMIT, OPERATOR, SETUP_WAIT, TIMING_FAULT,
        ELECTRICAL_FAULT, MOTOR_FAULT, IO_FAULT, CONFIG_FAULT, CLEANUP_FAULT;
        public boolean fault(){return this!=COMPLETE&&this!=TIME_LIMIT&&this!=OPERATOR&&this!=SETUP_WAIT;}
    }

    // Faults take priority even if the stop button or deadline coincides with a violation.
    public static End check(double elapsed,double dt,double age,boolean stop) {
        if(!Double.isFinite(dt)||dt<=0||dt>LOOP||!Double.isFinite(age)||age<0||age>AGE
                ||!Double.isFinite(elapsed)||elapsed<0)return End.TIMING_FAULT;
        if(stop)return End.OPERATOR;
        return elapsed>=SESSION?End.TIME_LIMIT:null;
    }

    public static String electrical(double v,double fly,double transfer,double sum,double highSeconds){
        if(!Double.isFinite(v)||v<11.5||v>16)return "Battery outside 11.5..16 V: "+v;
        if(!Double.isFinite(fly)||fly<0||fly>=7.5)return "Flywheel outside [0,7.5) A: "+fly;
        if(!Double.isFinite(transfer)||transfer<0)return "Invalid transfer A: "+transfer;
        if(!Double.isFinite(sum)||sum>=10)return "Total current limit 10 A: "+sum;
        if(fly>=6&&highSeconds>=.25)return "Flywheel >=6 A for "+highSeconds+" s";
        return null;
    }

    public static int storedCap(int ms){
        return HomeShotInput.validCap(ms)&&ms%50==0?ms:1000;
    }
    public static String outcome(int exits,int misses){
        if(exits==0&&misses==0)return "UNRECORDED";
        return exits==0?"NO_EXIT":misses==0?"EXIT":"MIXED";
    }
}
