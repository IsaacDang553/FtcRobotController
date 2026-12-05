package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;

/** Small pose-bounded agitation. Swing reversals have no waypoint-settling pause. */
final class ShakeMotion {
    private enum State { SHAKING, RETURNING, COMPLETE, STOPPED, FAILED }
    static final double MAX_POWER = .35;
    static final double MIN_SWAY = .20, MAX_SWAY = .75;
    static final int MAX_CYCLES = 6;
    static final double MAX_HEADING = Math.toRadians(3);
    private static final double MAX_SAMPLE_GAP = .15;
    private static final double MAX_ROCK_SECONDS = 3;
    private static final double MAX_LEG_SECONDS = .65;
    private static final double MAX_RETURN_SECONDS = 1.2;
    private static final double POSITION_TOLERANCE = .15;
    private static final double HEADING_TOLERANCE = Math.toRadians(.8);
    private static final PoseVelocity2d ZERO = new PoseVelocity2d(new Vector2d(0,0),0);
    final Pose2d origin;
    private final Vector2d axis, normal;
    private final double power, sway;
    private final int legs;
    private final double started;
    private final double deadline;
    private static final double TIMED_RETURN_BUDGET = .8;
    private double lastTime, legStarted, returningAt, stableSince = Double.NaN;
    private int leg;
    private State state = State.SHAKING;
    private String message = "Shaking";
    private String incompleteReason = "";

    static String inputError(double degrees, double power, double sway, int cycles) {
        if (!Double.isFinite(degrees)) return "Enter a finite shake direction";
        if (!Double.isFinite(power) || power <= 0 || power > MAX_POWER)
            return "Shake power must be greater than 0 and at most 0.35";
        if (!Double.isFinite(sway) || sway < MIN_SWAY || sway > MAX_SWAY)
            return "Sway must be from 0.20 to 0.75 inches each side";
        if (cycles < 1 || cycles > MAX_CYCLES) return "Use 1 to 6 shake cycles";
        return "";
    }
    ShakeMotion(Pose2d origin, double degrees, double power, double sway, int cycles, double now) {
        this(origin,degrees,power,sway,cycles,now,Double.NaN);
    }
    static ShakeMotion timed(Pose2d origin,double degrees,double power,double sway,double now,double deadline) {
        if(!Double.isFinite(deadline)||deadline<=now)throw new IllegalArgumentException("Timed shake budget elapsed");
        return new ShakeMotion(origin,degrees,power,sway,1,now,deadline);
    }
    private ShakeMotion(Pose2d origin, double degrees, double power, double sway, int cycles, double now, double deadline) {
        String error = inputError(degrees,power,sway,cycles);
        if (!error.isEmpty() || !valid(origin,ZERO) || !Double.isFinite(now))
            throw new IllegalArgumentException(error.isEmpty()?"Shake pose or clock unavailable":error);
        this.origin=origin;this.power=power;this.sway=sway;this.deadline=deadline;
        legs=Double.isNaN(deadline)?2*cycles:Integer.MAX_VALUE;
        double angle=Math.toRadians(Math.IEEEremainder(degrees,360));
        axis=origin.heading.times(new Vector2d(Math.cos(angle),Math.sin(angle)));
        normal=new Vector2d(-axis.y,axis.x);
        started=lastTime=legStarted=now;
    }
    PoseVelocity2d update(Pose2d pose, PoseVelocity2d velocity, double now) {
        if (!active()) return ZERO;
        if (!Double.isFinite(now) || now < lastTime || now-lastTime > MAX_SAMPLE_GAP)
            return fail("Shake stopped: pose update delayed or clock invalid");
        lastTime=now;
        if(!Double.isNaN(deadline)&&now>=deadline)return fail("Shake stopped: timed budget reached");
        if (!valid(pose,velocity)) return fail("Shake stopped: odometry unavailable");
        Vector2d delta=pose.position.minus(origin.position);
        double along=dot(delta,axis), across=dot(delta,normal);
        double headingError=origin.heading.minus(pose.heading);
        if (Math.abs(headingError)>MAX_HEADING)
            return fail("Shake stopped: heading limit exceeded");
        // Measured guard, not a guarantee against further mechanical coasting after power is cut.
        if (delta.norm()>sway+.30 || Math.abs(across)>.30)
            return fail("Shake stopped: position limit exceeded");
        Vector2d fieldVelocity=pose.heading.times(velocity.linearVel);
        if (state==State.SHAKING) {
            if (!Double.isNaN(deadline)&&now>=deadline-TIMED_RETURN_BUDGET) beginReturn(now,"");
            else if (Double.isNaN(deadline)&&now-started>=MAX_ROCK_SECONDS) beginReturn(now,"Shake time limit reached");
            else if (now-legStarted>=MAX_LEG_SECONDS) beginReturn(now,"Shake swing did not reach its target");
            else {
                double sign=(leg%2==0)?1:-1;
                if (sign*along>=sway) {
                    leg++;legStarted=now;
                    if (leg>=legs) beginReturn(now,"");
                }
            }
        }
        double turn=clip(1.6*headingError-.10*velocity.angVel,.10);
        if (state==State.RETURNING) {
            if (now-returningAt>=(Double.isNaN(deadline)?MAX_RETURN_SECONDS:TIMED_RETURN_BUDGET))
                return fail("Shake stopped: recenter timed out");
            boolean close=delta.norm()<=POSITION_TOLERANCE && Math.abs(headingError)<=HEADING_TOLERANCE;
            boolean still=velocity.linearVel.norm()<1.5 && Math.abs(velocity.angVel)<Math.toRadians(8);
            if (close && still) {
                if (Double.isNaN(stableSince)) stableSince=now;
                if (now-stableSince>=.08) {
                    state=incompleteReason.isEmpty()?State.COMPLETE:State.FAILED;
                    message=incompleteReason.isEmpty()?"Complete: recentered":incompleteReason+"; recentered";
                    return ZERO;
                }
            } else stableSince=Double.NaN;
            Vector2d fieldPower=delta.times(-.75).plus(fieldVelocity.times(-.06));
            if (delta.norm()<=POSITION_TOLERANCE) fieldPower=new Vector2d(0,0);
            else if (fieldPower.norm()>1e-9 && fieldPower.norm()<.12 && fieldVelocity.norm()<1)
                fieldPower=fieldPower.times(.12/fieldPower.norm());
            return limit(pose.heading.inverse().times(fieldPower),turn,Math.min(power,.20));
        }
        double sign=(leg%2==0)?1:-1;
        double crossPower=clip(-.5*across-.04*dot(fieldVelocity,normal),.05);
        Vector2d fieldPower=axis.times(sign*power).plus(normal.times(crossPower));
        message=Double.isNaN(deadline)?"Shaking "+(leg/2+1)+" / "+(legs/2):"Shaking (timed)";
        return limit(pose.heading.inverse().times(fieldPower),turn,power);
    }
    private void beginReturn(double now,String reason) {
        state=State.RETURNING;returningAt=now;incompleteReason=reason;message="Recentering";
    }
    void stop(String reason) { if(active()){state=State.STOPPED;message=reason;} }
    private PoseVelocity2d fail(String reason) { state=State.FAILED;message=reason;return ZERO; }
    boolean active(){return state==State.SHAKING||state==State.RETURNING;}
    boolean ok(){return state==State.COMPLETE;}
    String status(){return message;}
    private static double dot(Vector2d a,Vector2d b){return a.x*b.x+a.y*b.y;}
    private static double clip(double x,double limit){return Math.max(-limit,Math.min(limit,x));}
    private static boolean valid(Pose2d p,PoseVelocity2d v) {
        return p!=null&&v!=null&&Double.isFinite(p.position.x)&&Double.isFinite(p.position.y)
                &&Double.isFinite(p.heading.toDouble())&&Double.isFinite(v.linearVel.x)
                &&Double.isFinite(v.linearVel.y)&&Double.isFinite(v.angVel);
    }
    private static PoseVelocity2d limit(Vector2d translation,double turn,double peak) {
        double largest=Math.max(Math.max(Math.abs(translation.x-translation.y-turn),Math.abs(translation.x+translation.y-turn)),
                Math.max(Math.abs(translation.x-translation.y+turn),Math.abs(translation.x+translation.y+turn)));
        double scale=largest>peak?peak/largest:1;
        return new PoseVelocity2d(translation.times(scale),turn*scale);
    }
}
