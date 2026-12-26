package org.firstinspires.ftc.teamcode.advanced;

/** Pure voltage-domain controller for offline tests. NOT wired into any hardware or OpMode.
 * Plant: tau*rpmDot + rpm = gain*(voltage-deadVoltage) for positive drive.
 * PI gains from pole placement; back-calculation by conditional integration.
 */
public final class FlywheelModelController {
    private final double gain,dead,tau,maximumMeasuredVoltage,maximumMeasuredRpm,kp,ki;
    private double integral;
    public FlywheelModelController(double gain,double dead,double tau,double maximumMeasuredVoltage,double maximumMeasuredRpm){
        if(!positive(gain)||!Double.isFinite(dead)||dead<0||!positive(tau)||!positive(maximumMeasuredVoltage)||maximumMeasuredVoltage<=dead||!positive(maximumMeasuredRpm))throw new IllegalArgumentException("Invalid identified plant");
        this.gain=gain;this.dead=dead;this.tau=tau;this.maximumMeasuredVoltage=maximumMeasuredVoltage;this.maximumMeasuredRpm=maximumMeasuredRpm;
        // Desired repeated closed-loop pole -1/tau. Conservative initial bandwidth.
        // Characteristic: tau*s^2+(1+gain*kp)*s+gain*ki.
        kp=1/gain;ki=1/(gain*tau);
    }
    private static boolean positive(double x){return Double.isFinite(x)&&x>0;}
    private static double clamp(double x,double a,double b){return Math.max(a,Math.min(b,x));}
    public void reset(){integral=0;}
    public double proportionalGain(){return kp;}
    public double integralGain(){return ki;}
    public double duty(double targetRpm,double actualRpm,double battery,double dt,double dutyCap){
        if(!Double.isFinite(targetRpm)||!Double.isFinite(actualRpm)||actualRpm<0||!positive(battery)||!positive(dt)||dt>.25||!Double.isFinite(dutyCap)||dutyCap<0||dutyCap>.45||targetRpm<0||targetRpm>maximumMeasuredRpm){reset();throw new IllegalArgumentException("Invalid or out-of-range controller input");}
        if(targetRpm==0){reset();return 0;}
        double limit=Math.min(maximumMeasuredVoltage,battery*dutyCap),ff=dead+targetRpm/gain;
        if(ff>maximumMeasuredVoltage){reset();throw new IllegalArgumentException("Target outside measured voltage range");}
        double error=targetRpm-actualRpm;
        double tentative=clamp(integral+ki*error*dt,-limit,limit);
        double raw=ff+kp*error+tentative;
        if((raw<=limit&&raw>=0)||(raw>limit&&error<0)||(raw<0&&error>0))integral=tentative;
        return clamp(ff+kp*error+integral,0,limit)/battery;
    }
}
