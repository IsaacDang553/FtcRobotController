package org.firstinspires.ftc.teamcode.advanced;
/** A second fresh RB press stops, never restarts inside a powered session. */
public final class HomeShotInput {
    private boolean previous, running=true;
    public HomeShotInput(boolean initialRB){previous=initialRB;}
    public boolean update(boolean rb){if(rb&&!previous)running=false;previous=rb;return running;}
    public static boolean normalStop(String status){return status!=null&&(status.equals("Operator RB off")||status.equals("Operator BACK stop")||status.equals("Operator A released before feed command")||status.equals("Session deadline reached")||status.equals("Insufficient time for another pulse"));}
    public static boolean validCap(int ms){return ms>=50&&ms<=3000;}
    public static int adjust(int ms,int delta){return Math.max(50,Math.min(3000,ms+delta));}
}
