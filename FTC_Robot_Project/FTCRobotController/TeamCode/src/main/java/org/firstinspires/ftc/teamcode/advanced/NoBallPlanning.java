package org.firstinspires.ftc.teamcode.advanced;
/** Pure read-only timing and electrical headroom calculations. Never authorizes feed or writes hardware. */
public final class NoBallPlanning {
    private NoBallPlanning(){}
    private static void finiteNonnegative(double v){if(!Double.isFinite(v)||v<0)throw new IllegalArgumentException("invalid nonnegative input");}
    public static double voltageHeadroom(double battery,double predictedHoldVolts){
        finiteNonnegative(predictedHoldVolts);
        if(!Double.isFinite(battery)||battery<11.5||battery>16)throw new IllegalArgumentException("outside diagnostic voltage envelope");
        return Math.min(6.65,.56*battery)-predictedHoldVolts;
    }
    /** All durations are empirical estimates for the same route and comparable battery state. */
    public static double serialSeconds(double drive,double stationaryReady){finiteNonnegative(drive);finiteNonnegative(stationaryReady);return drive+stationaryReady;}
    public static double concurrentSeconds(double drive,double concurrentReady){finiteNonnegative(drive);finiteNonnegative(concurrentReady);return Math.max(drive,concurrentReady);}
    public static double estimatedSaving(double drive,double stationaryReady,double concurrentReady){return serialSeconds(drive,stationaryReady)-concurrentSeconds(drive,concurrentReady);}
    /** Latest start to finish a task and retain a reserved parking interval; negative means infeasible. */
    public static double latestStart(double remaining,double task,double parkReserve){finiteNonnegative(remaining);finiteNonnegative(task);finiteNonnegative(parkReserve);return remaining-task-parkReserve;}
}
