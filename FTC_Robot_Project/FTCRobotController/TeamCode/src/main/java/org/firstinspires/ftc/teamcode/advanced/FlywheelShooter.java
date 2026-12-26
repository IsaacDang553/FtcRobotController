package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;

import java.util.Iterator;

/** Encoder-regulated speed and one servo cycle per accepted shot request. */
final class FlywheelShooter {
    private static final double SPIN_UP_TIMEOUT = 4.0;
    private static final double ELECTRICAL_SAMPLE_SECONDS = 0.10;
    private static final String[] DRIVE_NAMES = {"frontLeft", "backLeft", "frontRight", "backRight"};

    private final DcMotorEx wheel;
    private final Servo feeder;
    private final DistanceSensor stagedBall;
    private final double ticksPerRev = AdvancedSettings.WHEEL_TICKS_PER_REV;
    private final double maxRpm = AdvancedSettings.MAX_WHEEL_RPM;
    private double rpmTolerance = AdvancedSettings.RPM_TOLERANCE;
    private double settleSeconds = AdvancedSettings.RPM_SETTLE_SECONDS;
    private final double recoveryExtraRpm = AdvancedSettings.FLYWHEEL_RECOVERY_EXTRA_RPM;
    private final double recoverySeconds = AdvancedSettings.FLYWHEEL_RECOVERY_SECONDS;
    private final double currentLimit = AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_AMPS;
    private final double currentLimitSeconds = AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_SECONDS;
    private final double rest = AdvancedSettings.FEEDER_REST_POSITION;
    private final double push = AdvancedSettings.FEEDER_PUSH_POSITION;
    private final double pushSeconds = AdvancedSettings.FEEDER_PUSH_SECONDS;
    private final double restSeconds = AdvancedSettings.FEEDER_REST_SECONDS;
    private final double stagedDistance = AdvancedSettings.STAGED_BALL_DISTANCE;
    private final String idleStatus;
    private final String feederStatus;

    private enum Feed { IDLE, PUSHING, RETURNING }

    private Feed feed = Feed.IDLE;
    private VoltageSensor battery;
    private double deadline;
    private double target;
    private double commandRpm;
    private double actual;
    private double motorCommandRpm;
    private PIDFCoefficients velocityPidf;
    private final FlywheelVelocityTrim velocityTrim = new FlywheelVelocityTrim();
    private boolean velocityTrimEnabled;
    private boolean recoveryAssist = AdvancedSettings.FLYWHEEL_RECOVERY_ASSIST;
    private boolean recoveryArmed;
    private double recoveryUntil = Double.NaN;
    private double overspeedMargin = Double.POSITIVE_INFINITY;
    private boolean overspeedCoasting = true;
    private double coastingSince = Double.NaN;
    private double rampRate = AdvancedSettings.FLYWHEEL_RAMP_RPM_PER_SECOND;
    private double spinStart;
    private double lastUpdate = Double.NaN;
    private double lastInBand = Double.NaN;
    private double inBandSince = Double.NaN;
    private double firstSpinUp = Double.NaN;
    private double electricalSampleAt = Double.NEGATIVE_INFINITY;
    private double highCurrentSince = Double.NaN;
    private double currentAmps = Double.NaN;
    private double batteryVolts = Double.NaN;
    private double holdStartVolts = Double.NaN;
    private boolean atSpeed;
    private boolean fault;
    private int pulses;
    private String status;
    private String lastRequest = "";
    private Telemetry shotTelemetry;
    private final Telemetry.Item[] shotRows = new Telemetry.Item[8];
    private int shotRowCount;

    static FlywheelShooter open(HardwareMap map, boolean withFeeder) {
        String wheelName = AdvancedSettings.FLYWHEEL_MOTOR.trim();
        DcMotorEx wheel = wheelName.isEmpty() ? null : map.tryGet(DcMotorEx.class, wheelName);
        String motorState = wheelName.isEmpty() ? "Set FLYWHEEL_MOTOR" : "Motor unavailable: " + wheelName;
        if (wheel != null) {
            motorState = "Idle";
            for (String driveName : DRIVE_NAMES) {
                DcMotorEx driveMotor = map.tryGet(DcMotorEx.class, driveName);
                if (driveMotor != null && driveMotor.getController() == wheel.getController()
                        && driveMotor.getPortNumber() == wheel.getPortNumber()) {
                    wheel = null;
                    motorState = "Flywheel maps to a drive motor";
                    break;
                }
            }
            if (wheel != null && !validWheelConfig()) {
                wheel = null;
                motorState = "Set wheel encoder scale and RPM limits";
            }
        }

        String feederName = AdvancedSettings.FEEDER_SERVO.trim();
        String stagedName = AdvancedSettings.STAGED_BALL_SENSOR.trim();
        Servo feeder = null;
        DistanceSensor stagedBall = null;
        String feederState = withFeeder ? "Set FEEDER_SERVO and travel" : "RPM test";
        if (wheel != null && withFeeder && !feederName.isEmpty() && validFeederConfig()) {
            feeder = map.tryGet(Servo.class, feederName);
            feederState = feeder == null ? "Servo unavailable: " + feederName : "Configured";
            if (feeder != null && !stagedName.isEmpty()) {
                stagedBall = map.tryGet(DistanceSensor.class, stagedName);
                if (stagedBall == null || !(AdvancedSettings.STAGED_BALL_DISTANCE > 0)
                        || !Double.isFinite(AdvancedSettings.STAGED_BALL_DISTANCE)) {
                    feeder = null;
                    feederState = "Check staged ball sensor";
                }
            }
        }

        FlywheelShooter shooter = new FlywheelShooter(wheel, feeder, stagedBall, motorState, feederState);
        Iterator<VoltageSensor> sensors = map.voltageSensor.iterator();
        shooter.battery = sensors.hasNext() ? sensors.next() : null;
        try {
            if (wheel != null) {
                wheel.setPower(0);
                wheel.setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);
                wheel.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
                wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
                if (AdvancedSettings.USE_CUSTOM_FLYWHEEL_PIDF) {
                    wheel.setVelocityPIDFCoefficients(AdvancedSettings.FLYWHEEL_PID_P,
                            AdvancedSettings.FLYWHEEL_PID_I, AdvancedSettings.FLYWHEEL_PID_D,
                            AdvancedSettings.FLYWHEEL_PID_F);
                }
                shooter.velocityPidf = wheel.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            }
            if (feeder != null) {
                feeder.setPosition(shooter.rest);
            }
        } catch (RuntimeException failure) {
            shooter.stop();
            throw failure;
        }
        return shooter;
    }

    FlywheelShooter(DcMotorEx wheel, Servo feeder, DistanceSensor stagedBall,
                     String idleStatus, String feederStatus) {
        this.wheel = wheel;
        this.feeder = feeder;
        this.stagedBall = stagedBall;
        this.idleStatus = idleStatus;
        this.feederStatus = feederStatus;
        status = idleStatus;
    }

    private boolean voltageHold, modelPowered;
    private HardwareMap modelMap;
    private VoltageHoldPI modelPI;
    private double modelStart, modelLast, modelFiltered, modelDuty, modelHigh=Double.NaN;
    private DcMotorEx[] modelLoads;
    void enableVoltageHold(HardwareMap map){voltageHold=true;modelMap=map;}
    private boolean sameMotor(DcMotorEx a,DcMotorEx b){return a.getController()==b.getController()&&a.getPortNumber()==b.getPortNumber();}
    private void modelUpdate(double now,double rpm){
        // Only flywheel writes: existing manual transfer/intake remain independently controlled.
        lastUpdate=now;
        if(wheel==null)return;
        actual=wheel.getVelocity()*60/ticksPerRev;
        if(rpm==0){if(modelPowered||target!=0)stop();fault=false;status=idleStatus;return;}
        if(fault)return;
        if(rpm!=2250||ticksPerRev!=28||!Double.isFinite(maxRpm)||maxRpm<2350){fail("Model: 2250 RPM and 28 encoder ticks required");return;}
        batteryVolts=battery==null?Double.NaN:battery.getVoltage();currentAmps=wheel.getCurrent(CurrentUnit.AMPS);
        if(!Double.isFinite(actual)||actual< -100||actual>=2350||!Double.isFinite(batteryVolts)||batteryVolts<11.5||batteryVolts>16||!Double.isFinite(currentAmps)||currentAmps<0||currentAmps>=7.5){fail("Model: RPM, voltage or current guard");return;}
        if(!modelPowered){
            if(batteryVolts<12.4||Math.abs(actual)>50||Math.abs(wheel.getPower())>.001){fail("Model: recharge (12.4 V) and wait for full stop");return;}
            String[] names={"frontLeft","backLeft","frontRight","backRight","transfer","testmotor1"};
            modelLoads=new DcMotorEx[names.length];
            for(int i=0;i<names.length;i++){
                DcMotorEx m=modelMap.tryGet(DcMotorEx.class,names[i]);
                if(m==null&&i<5){fail("Model: missing motor "+names[i]);return;}
                if(m==null)continue;
                if(sameMotor(m,wheel)){fail("Model: motor alias");return;}
                for(int j=0;j<i;j++)if(modelLoads[j]!=null&&sameMotor(m,modelLoads[j])){fail("Model: load motor alias");return;}
                double p=m.getPower(),v=m.getVelocity();if(!Double.isFinite(p)||Math.abs(p)>.001||!Double.isFinite(v)||Math.abs(v)>50){fail("Model: start while stationary, other motors stopped");return;}
                modelLoads[i]=m;
            }
            modelPI=new VoltageHoldPI();modelFiltered=Math.max(0,actual);modelDuty=0;modelStart=modelLast=now;modelHigh=Double.NaN;
            target=commandRpm=motorCommandRpm=rpm;inBandSince=firstSpinUp=Double.NaN;atSpeed=false;
            modelPowered=true;wheel.setPower(0);wheel.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);status="Model spin-up";return;
        }
        double dt=now-modelLast;
        if(now-modelStart>=20.5||dt>.25||dt<0){fail("Model: session duration or timing guard");return;}
        if(wheel.getMode()!=DcMotor.RunMode.RUN_WITHOUT_ENCODER||wheel.getDirection()!=AdvancedSettings.FLYWHEEL_DIRECTION||!Double.isFinite(wheel.getPower())||Math.abs(wheel.getPower()-modelDuty)>.01){fail("Model: conflicting flywheel command");return;}
        double sum=currentAmps;
        for(int i=0;i<modelLoads.length;i++)if(modelLoads[i]!=null){DcMotorEx m=modelLoads[i];double c=m.getCurrent(CurrentUnit.AMPS),p=m.getPower();if(!Double.isFinite(c)||c<0||!Double.isFinite(p)||(i<4&&(c>=3||Math.abs(p)>.20001))){fail("Model: concurrent motor guard");return;}sum+=c;}
        if(!Double.isFinite(sum)||sum>=10){fail("Model: combined motor current guard");return;}
        if(currentAmps>=6){if(Double.isNaN(modelHigh))modelHigh=now;else if(now-modelHigh>=.25){fail("Model: sustained current guard");return;}}else modelHigh=Double.NaN;
        if(now-modelStart>2&&modelDuty>.30&&actual<100){fail("Model: no speed guard");return;}
        // Readiness polling may happen much faster than the 20 ms monitor.
        if(Math.abs(actual-rpm)>100){inBandSince=Double.NaN;atSpeed=false;}
        if(dt<.005)return;
        modelFiltered+=(Math.max(0,actual)-modelFiltered)*(1-Math.exp(-dt/.12));
        double band=Math.min(60,readyBandRpm());
        if(Math.abs(modelFiltered-rpm)<=band&&Math.abs(actual-rpm)<=100){if(Double.isNaN(inBandSince))inBandSince=now;atSpeed=now-inBandSince>=.5;}else{inBandSince=Double.NaN;atSpeed=false;}
        if(atSpeed&&Double.isNaN(firstSpinUp))firstSpinUp=now-modelStart;
        double next=modelPI.update(modelFiltered,batteryVolts,dt);
        if(System.nanoTime()*1e-9-now>.10||System.nanoTime()*1e-9-modelStart>=20.5){fail("Model: stale motor command");return;}
        wheel.setPower(next);modelDuty=next;modelLast=now;
        status=atSpeed?"Model READY":next*batteryVolts>=VoltageHoldPI.limit(batteryVolts)-.03?"Model voltage limited":"Model spin-up / recovery";
    }
    void update(double now, double rpm, boolean feedAllowed, boolean request) {
        if(voltageHold){modelUpdate(now,rpm);return;}
        double dt = Double.isNaN(lastUpdate) ? 0 : Math.max(0, Math.min(0.1, now - lastUpdate));
        lastUpdate = now;
        if (wheel == null) {
            if (request) {
                lastRequest = idleStatus;
            }
            return;
        }
        actual = wheel.getVelocity() * 60 / ticksPerRev;
        boolean newElectricalSample = now - electricalSampleAt >= ELECTRICAL_SAMPLE_SECONDS;
        if (newElectricalSample) {
            electricalSampleAt = now;
            sampleElectrical();
        }
        if (rpm == 0) {
            if (target != 0 || feed != Feed.IDLE) {
                stop();
            }
            fault = false;
            highCurrentSince = Double.NaN;
            status = idleStatus;
            if (request) {
                lastRequest = "Hold spin-up and select a shot RPM";
            }
            return;
        }
        if (fault) {
            return;
        }
        if (!validRpm(rpm)) {
            fail("Shot RPM outside the configured range");
            return;
        }
        if (!Double.isFinite(actual)) {
            fail("Encoder velocity unavailable");
            return;
        }
        if (target != rpm) {
            retract();
            velocityTrim.reset();
            target = rpm;
            holdStartVolts = validBatteryVoltage(batteryVolts) ? batteryVolts : Double.NaN;
            spinStart = now;
            lastInBand = inBandSince = firstSpinUp = Double.NaN;
            recoveryUntil = Double.NaN;
            recoveryArmed = false;
            atSpeed = false;
        }

        boolean wasCoasting = !Double.isNaN(coastingSince);
        // Legacy coasting is optional. In continuous mode the Hub keeps the same velocity target
        // and reduces its own output on overspeed; the margin only constrains the READY band.
        boolean coasting = overspeedCoasting
                && actual - target > overspeedMargin * (wasCoasting ? 0.5 : 1);
        if (coasting) {
            if (!wasCoasting) {
                wheel.setVelocity(0);
                commandRpm = motorCommandRpm = 0;
                highCurrentSince = Double.NaN;
                recoveryUntil = Double.NaN;
                recoveryArmed = false;
                coastingSince = now;
            } else if (now - coastingSince > SPIN_UP_TIMEOUT) {
                fail("Flywheel speed did not fall after cutting drive");
                return;
            }
        } else {
            double rampFrom = commandRpm;
            if (wasCoasting) {
                rampFrom = Math.max(0, Math.min(actual, target));
                coastingSince = lastInBand = Double.NaN;
            }
            double error = target - rampFrom;
            double step = rampRate * dt;
            double nextCommand = rampRate == 0 || Math.abs(error) <= step
                    ? target : rampFrom + Math.copySign(step, error);
            commandRpm = nextCommand;
            if (recoveryAssist && recoveryArmed && commandRpm == target && actual < target - readyBandRpm()) {
                recoveryUntil = now + recoverySeconds;
                recoveryArmed = false;
            }
            if (now >= recoveryUntil || actual >= target - readyBandRpm()) {
                recoveryUntil = Double.NaN;
            }
            double driveRpm = commandRpm;
            if (Double.isFinite(recoveryUntil)) {
                driveRpm = Math.min(maxRpm, target + Math.min(recoveryExtraRpm, target * 0.10));
            }
            if (velocityTrimEnabled && !overspeedCoasting && !recoveryAssist && commandRpm == target) {
                velocityTrim.setSupplyScale(supplyAssistScale());
                driveRpm = velocityTrim.update(now, target, actual, maxRpm, toleranceRpm(target));
            } else {
                velocityTrim.reset();
            }
            if (driveRpm != motorCommandRpm) {
                motorCommandRpm = driveRpm;
                wheel.setVelocity(driveRpm * ticksPerRev / 60);
            }
        }
        if (newElectricalSample && currentLimit > 0 && commandRpm > 0 && currentLimitExceeded(now)) {
            return;
        }

        boolean rampComplete = commandRpm == target;
        boolean inBand = rampComplete && Double.isNaN(recoveryUntil)
                && !velocityTrim.assisting() && Math.abs(actual - target) <= readyBandRpm();
        if (rampComplete && (inBand || Double.isNaN(lastInBand))) {
            lastInBand = now;
        }
        if (inBand && feed != Feed.PUSHING) {
            if (Double.isNaN(inBandSince)) {
                inBandSince = now;
            }
            atSpeed = now - inBandSince >= settleSeconds;
            recoveryArmed |= atSpeed;
            if (atSpeed && Double.isNaN(firstSpinUp)) {
                firstSpinUp = now - spinStart;
            }
        } else {
            inBandSince = Double.NaN;
            atSpeed = false;
        }
        if (rampComplete && now - lastInBand > SPIN_UP_TIMEOUT) {
            fail("RPM timeout. Check encoder and setpoint");
            return;
        }
        status = coasting ? "Coasting after overspeed"
                : rpmReady() ? "READY RPM" : velocityCorrectionLimited()
                ? "Correction limit: check load / voltage / PIDF" : "Spin-up / recovery";

        if (feed == Feed.PUSHING && (!feedAllowed || now >= deadline)) {
            boolean delivered = feedAllowed && now >= deadline;
            retract();
            feed = Feed.RETURNING;
            deadline = now + restSeconds;
            if (delivered) {
                pulses++;
            }
            lastRequest = delivered ? "Feed pulse complete" : "Feed interrupted";
        }
        if (feed == Feed.RETURNING && now >= deadline) {
            feed = Feed.IDLE;
        }
        if (request) {
            requestFeed(now, feedAllowed);
        }
    }

    private void requestFeed(double now, boolean allowed) {
        if (feeder == null) {
            lastRequest = feederStatus;
        } else if (feed != Feed.IDLE) {
            lastRequest = "Feeder cycling";
        } else if (!allowed || !atSpeed) {
            lastRequest = "Waiting for aim or RPM";
        } else if (!ballIsStaged()) {
            lastRequest = "Waiting for staged ball";
        } else {
            // Record the active state before the write so stop() can retract after a write error.
            feed = Feed.PUSHING;
            atSpeed = false;
            inBandSince = Double.NaN;
            status = "Feeding";
            feeder.setPosition(push);
            deadline = now + pushSeconds;
            lastRequest = "Feeding one ball";
        }
    }

    private void sampleElectrical() {
        // Some setups do not expose every electrical reading.
        try {
            currentAmps = wheel.getCurrent(CurrentUnit.AMPS);
        } catch (UnsupportedOperationException | IllegalStateException unavailable) {
            currentAmps = Double.NaN;
        }
        try {
            batteryVolts = battery == null ? Double.NaN : battery.getVoltage();
        } catch (UnsupportedOperationException | IllegalStateException unavailable) {
            batteryVolts = Double.NaN;
        }
    }

    private static boolean validBatteryVoltage(double volts) {
        return Double.isFinite(volts) && volts > 0;
    }

    private double supplyAssistScale() {
        if (!AdvancedSettings.FLYWHEEL_SAG_BACKOFF || !validBatteryVoltage(batteryVolts)) return 1;
        if (!validBatteryVoltage(holdStartVolts)) holdStartVolts = batteryVolts;
        double start = AdvancedSettings.FLYWHEEL_SAG_START_VOLTS;
        double full = AdvancedSettings.FLYWHEEL_SAG_FULL_VOLTS;
        if (!Double.isFinite(start) || !Double.isFinite(full) || start <= 0 || full <= start) return 1;
        double sag = holdStartVolts - batteryVolts;
        return Math.max(0, Math.min(1, (full - sag) / (full - start)));
    }

    private boolean currentLimitExceeded(double now) {
        if (!Double.isFinite(currentAmps)) {
            fail("Flywheel current unavailable");
            return true;
        }
        if (currentAmps < currentLimit) {
            highCurrentSince = Double.NaN;
            return false;
        }
        if (Double.isNaN(highCurrentSince)) {
            highCurrentSince = now;
        }
        if (now - highCurrentSince >= currentLimitSeconds) {
            fail("Flywheel current limit reached");
            return true;
        }
        return false;
    }

    private boolean ballIsStaged() {
        if (stagedBall == null) {
            return true;
        }
        double distance = stagedBall.getDistance(DistanceUnit.INCH);
        return distance > 0 && distance <= stagedDistance;
    }

    void stop() {
        try {
            retract();
        } finally {
            target = commandRpm = motorCommandRpm = 0;
            holdStartVolts = Double.NaN;
            velocityTrim.setSupplyScale(1);
            velocityTrim.reset();
            recoveryUntil = Double.NaN;
            recoveryArmed = false;
            coastingSince = lastInBand = inBandSince = highCurrentSince = Double.NaN;
            atSpeed = false;
            if (wheel != null && voltageHold) {
                try{wheel.setPower(0);if(modelPowered)wheel.setMode(DcMotor.RunMode.RUN_USING_ENCODER);wheel.setPower(0);}finally{modelPowered=false;modelDuty=0;modelPI=null;}
            } else if (wheel != null) {
                // Write a zero target through the same SDK API used for positive targets.
                wheel.setVelocity(0);
            }
        }
    }

    private void retract() {
        if (feed != Feed.IDLE) {
            feeder.setPosition(rest);
            feed = Feed.IDLE;
        }
    }

    private void fail(String message) {
        stop();
        fault = true;
        status = message;
    }

    boolean validRpm(double rpm) {
        return wheel != null && rpm > 0 && rpm <= maxRpm && Double.isFinite(rpm);
    }

    void setRampRate(double rpmPerSecond) {
        if (!Double.isFinite(rpmPerSecond) || rpmPerSecond < 0) {
            throw new IllegalArgumentException("Flywheel ramp must be finite and nonnegative");
        }
        rampRate = rpmPerSecond;
    }

    boolean setOverspeedMargin(double extraRpm) {
        if (extraRpm == overspeedMargin) {
            return false;
        }
        overspeedMargin = extraRpm;
        inBandSince = Double.NaN;
        atSpeed = false;
        return true;
    }

    void setOverspeedCoasting(boolean enabled) {
        if (overspeedCoasting != enabled) {
            overspeedCoasting = enabled;
            inBandSince = Double.NaN;
            atSpeed = false;
        }
    }

    void setRecoveryAssist(boolean enabled) {
        recoveryAssist = enabled;
        if (!enabled) {
            recoveryUntil = Double.NaN;
        }
    }

    void setVelocityTrimEnabled(boolean enabled) {
        if (velocityTrimEnabled != enabled) {
            velocityTrimEnabled = enabled;
            velocityTrim.reset();
            inBandSince = Double.NaN;
            atSpeed = false;
        }
    }

    double velocityCorrectionRpm() { return velocityTrim.offsetRpm(); }
    void setSpinupAssist(boolean enabled) { velocityTrim.setSpinupAssist(enabled); }
    void setFastResponse(boolean enabled) { velocityTrim.setFastResponse(enabled); }

    private boolean velocityCorrectionLimited() {
        return velocityTrimEnabled && velocityTrim.limited() && target > 0
                && Math.abs(actual-target) > readyBandRpm();
    }

    void setReadySettleSeconds(double seconds) {
        if (!Double.isFinite(seconds) || seconds < .08 || seconds > 1)
            throw new IllegalArgumentException("RPM settling must be from 0.08 to 1 second");
        if (settleSeconds != seconds) {
            settleSeconds=seconds;inBandSince=Double.NaN;atSpeed=false;
        }
    }

    boolean recoveryAssistEnabled() {
        return recoveryAssist;
    }

    PIDFCoefficients velocityPidf() {
        return velocityPidf;
    }

    boolean setToleranceRpm(double tolerance) {
        if (!Double.isFinite(tolerance) || tolerance <= 0) {
            throw new IllegalArgumentException("Flywheel tolerance must be finite and positive");
        }
        if (tolerance == rpmTolerance) {
            return false;
        }
        rpmTolerance = tolerance;
        inBandSince = Double.NaN;
        atSpeed = false;
        recoveryArmed = false;
        recoveryUntil = Double.NaN;
        return true;
    }

    double toleranceRpm(double rpm) {
        return Math.min(voltageHold?60:overspeedMargin, Math.min(rpmTolerance, 0.10 * rpm));
    }

    boolean rpmReady() {
        return target > 0 && atSpeed && !fault && feed == Feed.IDLE && (!voltageHold || (modelPowered && Math.abs(actual-target)<=100 && System.nanoTime()*1e-9-modelLast<=.10));
    }

    void resetReadiness() {
        inBandSince = Double.NaN;
        atSpeed = false;
    }

    double sampleTime() { return voltageHold&&modelPowered?modelLast:lastUpdate; }
    double commandRpm() { return motorCommandRpm; }
    double settleSeconds() { return settleSeconds; }
    boolean ownsFeeder(Object controller, int port) {
        return feeder != null && feeder.getController() == controller && feeder.getPortNumber() == port;
    }

    private double readyBandRpm() {
        return toleranceRpm(target);
    }

    double actualRpm() {
        return actual;
    }

    double currentAmps() {
        return currentAmps;
    }

    double batteryVolts() {
        return batteryVolts;
    }

    double spinUpSeconds() {
        return firstSpinUp;
    }

    boolean canFeed() {
        return feeder != null;
    }

    boolean feeding() {
        return feed != Feed.IDLE;
    }

    boolean faulted() {
        return fault;
    }

    String status() {
        return status;
    }

    int pulses() {
        return pulses;
    }

    void showShotTelemetry(Telemetry telemetry) {
        showShotTelemetry(telemetry, target);
    }

    void showShotTelemetry(Telemetry telemetry, double selectedRpm) {
        // Replace only our own rows. This also works when a Blocks program disables
        // auto-clear to keep results visible; older RPM/tolerance rows must not accumulate.
        for (int i = 0; i < shotRowCount; i++) {
            if (shotRows[i] != null) {
                shotTelemetry.removeItem(shotRows[i]);
                shotRows[i] = null;
            }
        }
        shotTelemetry = telemetry;
        shotRowCount = 0;
        double displayedTarget = target > 0 ? target : validRpm(selectedRpm) ? selectedRpm : 0;
        if (displayedTarget > 0) {
            shotRow("Tolerance", "±%.1f RPM", toleranceRpm(displayedTarget));
            shotRow("Target RPM", "%.0f%s", displayedTarget, target > 0 ? "" : " | OFF");
            shotRow("Actual RPM", "%.0f | %s", actual,
                    target == 0 ? "OFF" : rpmReady() ? "READY" : "WAIT");
            if (fault || wheel == null || velocityCorrectionLimited()) {
                shotRow("Flywheel", "%s", status);
            }
        } else {
            shotRow("Flywheel", "%s", fault || wheel == null ? status : "OFF");
        }
        if(voltageHold){shotRow("Controller", "Voltage PI | %s",status);shotRow("Battery / duty", "%.2f V / %.1f%%",batteryVolts,modelDuty*100);shotRow("Filtered RPM", "%.0f",modelFiltered);}
    }

    private void shotRow(String caption, String format, Object... values) {
        shotRows[shotRowCount++] = shotTelemetry.addData(caption, format, values);
    }

    void show(Telemetry telemetry) {
        telemetry.addData("Flywheel", status);
        telemetry.addData("Target / actual RPM", "%.0f / %.0f", target, actual);
        if (target > 0 && overspeedCoasting && Double.isFinite(overspeedMargin)) {
            telemetry.addData("Overspeed cutoff RPM", "%.0f", target + overspeedMargin);
        }
        if (!Double.isNaN(firstSpinUp)) {
            telemetry.addData("Time to speed", "%.2f s", firstSpinUp);
        }
        telemetry.addData("Motor current / battery", "%.2f A / %.2f V", currentAmps, batteryVolts);
        telemetry.addData("Feeder", "%s | %s | Pulses %d", feederStatus, lastRequest, pulses);
    }

    private static boolean validWheelConfig() {
        return Double.isFinite(AdvancedSettings.WHEEL_TICKS_PER_REV) && AdvancedSettings.WHEEL_TICKS_PER_REV > 0
                && Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM) && AdvancedSettings.MAX_WHEEL_RPM > 0
                && Double.isFinite(AdvancedSettings.MAX_WHEEL_RPM * AdvancedSettings.WHEEL_TICKS_PER_REV)
                && Double.isFinite(AdvancedSettings.RPM_TOLERANCE) && AdvancedSettings.RPM_TOLERANCE > 0
                && Double.isFinite(AdvancedSettings.RPM_SETTLE_SECONDS) && AdvancedSettings.RPM_SETTLE_SECONDS > 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_RAMP_RPM_PER_SECOND)
                && AdvancedSettings.FLYWHEEL_RAMP_RPM_PER_SECOND >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_AMPS)
                && AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_AMPS >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_RECOVERY_EXTRA_RPM)
                && AdvancedSettings.FLYWHEEL_RECOVERY_EXTRA_RPM >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_RECOVERY_SECONDS)
                && AdvancedSettings.FLYWHEEL_RECOVERY_SECONDS > 0
                && AdvancedSettings.FLYWHEEL_RECOVERY_SECONDS <= 0.5
                && (!AdvancedSettings.USE_CUSTOM_FLYWHEEL_PIDF || validVelocityPidf())
                && (AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_AMPS == 0
                || Double.isFinite(AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_SECONDS)
                && AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_SECONDS > 0);
    }

    private static boolean validVelocityPidf() {
        return Double.isFinite(AdvancedSettings.FLYWHEEL_PID_P) && AdvancedSettings.FLYWHEEL_PID_P >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_PID_I) && AdvancedSettings.FLYWHEEL_PID_I >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_PID_D) && AdvancedSettings.FLYWHEEL_PID_D >= 0
                && Double.isFinite(AdvancedSettings.FLYWHEEL_PID_F) && AdvancedSettings.FLYWHEEL_PID_F > 0;
    }

    private static boolean validFeederConfig() {
        return AdvancedSettings.FEEDER_REST_POSITION >= 0 && AdvancedSettings.FEEDER_REST_POSITION <= 1
                && AdvancedSettings.FEEDER_PUSH_POSITION >= 0 && AdvancedSettings.FEEDER_PUSH_POSITION <= 1
                && AdvancedSettings.FEEDER_REST_POSITION != AdvancedSettings.FEEDER_PUSH_POSITION
                && AdvancedSettings.FEEDER_PUSH_SECONDS >= 0.05 && AdvancedSettings.FEEDER_PUSH_SECONDS <= 1
                && AdvancedSettings.FEEDER_REST_SECONDS >= 0.05 && AdvancedSettings.FEEDER_REST_SECONDS <= 1;
    }
}
