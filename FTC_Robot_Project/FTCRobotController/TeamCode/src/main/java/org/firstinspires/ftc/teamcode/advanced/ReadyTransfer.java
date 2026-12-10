package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** One bounded motor/CR-servo pulse. Access is serialized by the Blocks session. */
final class ReadyTransfer {
    private enum State { WAITING, FEEDING, RECOVERING, COMPLETE, STOPPED, TIMEOUT }

    private final DcMotorSimple actuator;
    private final double power;
    private final double runSeconds;
    private final double deadline;
    private double lastTime;
    private double poweredSeconds;
    private double output;
    private State state = State.WAITING;
    private String message = "Waiting for RPM";

    static String inputError(double power, double runMs, double timeoutMs) {
        if (!Double.isFinite(power) || power == 0 || Math.abs(power) > 1) {
            return "Use nonzero transfer power from -1 to 1";
        }
        if (!Double.isFinite(runMs) || runMs <= 0) {
            return "Powered time must be positive milliseconds";
        }
        if (!Double.isFinite(timeoutMs) || timeoutMs <= runMs) {
            return "Timeout must exceed powered time to allow RPM settling";
        }
        return "";
    }

    ReadyTransfer(DcMotorSimple actuator, double power, double runMs, double timeoutMs, double now) {
        String error = inputError(power, runMs, timeoutMs);
        if (actuator == null || !error.isEmpty() || !Double.isFinite(now)
                || !Double.isFinite(now + timeoutMs / 1000.0)) {
            throw new IllegalArgumentException(error.isEmpty() ? "Invalid transfer device or clock" : error);
        }
        this.actuator = actuator;
        this.power = power;
        runSeconds = runMs / 1000.0;
        deadline = now + timeoutMs / 1000.0;
        lastTime = now;
        actuator.setPower(0);
    }

    /** Returns true once when the powered pulse ends and a new RPM settle check is needed. */
    boolean update(double now, boolean rpmReady, boolean rpmHeld) {
        if (!active()) {
            return false;
        }
        if (!Double.isFinite(now) || now < lastTime) {
            stop("Transfer clock error");
            return false;
        }
        if (output != 0) {
            poweredSeconds += now - lastTime;
        }
        lastTime = now;
        if (!rpmHeld) {
            stop("Flywheel stopped, faulted, or feeder busy");
            return false;
        }
        if (now >= deadline) {
            writePower(0);
            state = State.TIMEOUT;
            message = "Transfer timed out";
            return false;
        }
        if (state == State.RECOVERING) {
            if (rpmReady) {
                state = State.COMPLETE;
                message = "Complete";
            }
            return false;
        }
        if (poweredSeconds >= runSeconds) {
            writePower(0);
            state = State.RECOVERING;
            message = "Waiting for RPM recovery";
            return true;
        }
        writePower(rpmReady ? power : 0);
        state = rpmReady ? State.FEEDING : State.WAITING;
        message = rpmReady ? "Feeding" : "Waiting for RPM";
        return false;
    }

    void stop(String reason) {
        // Always send zero, even if another hardware call threw or the task already finished.
        try {
            actuator.setPower(0);
        } finally {
            output = 0;
            if (active()) {
                state = State.STOPPED;
                message = reason;
            }
        }
    }

    private void writePower(double value) {
        if (value != output) {
            actuator.setPower(value);
            output = value;
        }
    }

    boolean active() {
        return state == State.WAITING || state == State.FEEDING || state == State.RECOVERING;
    }

    boolean complete() { return state == State.COMPLETE; }
    String status() { return message; }
}
