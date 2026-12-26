package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.hardware.HardwareMap;

/** Uses existing shooter control, WITHOUT opening or commanding the feeder. */
public final class LabFlywheel implements AutoCloseable {
    private final FlywheelShooter shooter;
    public LabFlywheel(HardwareMap map) {
        shooter=FlywheelShooter.open(map,false);
        shooter.setRampRate(0);
        shooter.setOverspeedCoasting(false);
        shooter.setRecoveryAssist(false);
        shooter.setVelocityTrimEnabled(AdvancedSettings.BLOCKS_FLYWHEEL_AUTO_TRIM);
        shooter.setSpinupAssist(AdvancedSettings.BLOCKS_FLYWHEEL_SPINUP_ASSIST);
        shooter.setFastResponse(AdvancedSettings.BLOCKS_FLYWHEEL_FAST_RESPONSE);
    }
    public void update(double rpm) {
        if(!shooter.validRpm(rpm)) throw new IllegalStateException("Flywheel unavailable or invalid RPM");
        shooter.update(System.nanoTime()*1e-9,rpm,false,false);
        if(shooter.faulted()) throw new IllegalStateException(shooter.status());
    }
    public double rpm(){return shooter.actualRpm();}
    public double amps(){return shooter.currentAmps();}
    public boolean ready(){return shooter.rpmReady();}
    @Override public void close(){shooter.stop();}
}
