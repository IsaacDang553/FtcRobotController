package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DistanceSensor;
import com.qualcomm.robotcore.hardware.HardwareMap;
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
    private final double rpmTolerance = AdvancedSettings.RPM_TOLERANCE;
    private final double settleSeconds = AdvancedSettings.RPM_SETTLE_SECONDS;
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
    private double overspeedMargin = Double.POSITIVE_INFINITY;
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
    private boolean atSpeed;
    private boolean fault;
    private int pulses;
    private String status;
    private String lastRequest = "";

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

    void update(double now, double rpm, boolean feedAllowed, boolean request) {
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
            target = rpm;
            spinStart = now;
            lastInBand = inBandSince = firstSpinUp = Double.NaN;
            atSpeed = false;
        }

        boolean wasCoasting = !Double.isNaN(coastingSince);
        // Resume within half the margin so encoder noise near the cutoff cannot chatter the motor.
        boolean coasting = actual - target > overspeedMargin * (wasCoasting ? 0.5 : 1);
        if (coasting) {
            if (!wasCoasting) {
                wheel.setVelocity(0);
                commandRpm = 0;
                highCurrentSince = Double.NaN;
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
            if (nextCommand != commandRpm) {
                commandRpm = nextCommand;
                wheel.setVelocity(commandRpm * ticksPerRev / 60);
            }
        }
        if (newElectricalSample && currentLimit > 0 && commandRpm > 0 && currentLimitExceeded(now)) {
            return;
        }

        boolean rampComplete = commandRpm == target;
        double band = Math.min(overspeedMargin, Math.min(rpmTolerance, 0.10 * target));
        boolean inBand = rampComplete && Math.abs(actual - target) <= band;
        if (rampComplete && (inBand || Double.isNaN(lastInBand))) {
            lastInBand = now;
        }
        if (inBand && feed == Feed.IDLE) {
            if (Double.isNaN(inBandSince)) {
                inBandSince = now;
            }
            atSpeed = now - inBandSince >= settleSeconds;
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
                : atSpeed ? "READY RPM" : rampComplete ? "Spin-up / recovery" : "Ramping";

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
            target = commandRpm = 0;
            coastingSince = lastInBand = inBandSince = highCurrentSince = Double.NaN;
            atSpeed = false;
            if (wheel != null) {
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

    boolean rpmReady() {
        return target > 0 && atSpeed && !fault && feed == Feed.IDLE;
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

    int pulses() {
        return pulses;
    }

    void show(Telemetry telemetry) {
        telemetry.addData("Flywheel", status);
        telemetry.addData("Target / actual RPM", "%.0f / %.0f", target, actual);
        if (target > 0 && Double.isFinite(overspeedMargin)) {
            telemetry.addData("Overspeed cutoff RPM", "%.0f", target + overspeedMargin);
        }
        if (target > 0 && Double.isNaN(coastingSince) && commandRpm != target) {
            telemetry.addData("Ramped command RPM", "%.0f", commandRpm);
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
                && (AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_AMPS == 0
                || Double.isFinite(AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_SECONDS)
                && AdvancedSettings.FLYWHEEL_CURRENT_LIMIT_SECONDS > 0);
    }

    private static boolean validFeederConfig() {
        return AdvancedSettings.FEEDER_REST_POSITION >= 0 && AdvancedSettings.FEEDER_REST_POSITION <= 1
                && AdvancedSettings.FEEDER_PUSH_POSITION >= 0 && AdvancedSettings.FEEDER_PUSH_POSITION <= 1
                && AdvancedSettings.FEEDER_REST_POSITION != AdvancedSettings.FEEDER_PUSH_POSITION
                && AdvancedSettings.FEEDER_PUSH_SECONDS >= 0.05 && AdvancedSettings.FEEDER_PUSH_SECONDS <= 1
                && AdvancedSettings.FEEDER_REST_SECONDS >= 0.05 && AdvancedSettings.FEEDER_REST_SECONDS <= 1;
    }
}
