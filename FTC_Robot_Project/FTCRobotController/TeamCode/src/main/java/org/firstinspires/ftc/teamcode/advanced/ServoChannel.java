package org.firstinspires.ftc.teamcode.advanced;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.Servo;

/** One physical servo, shared by all of its configuration-name aliases. */
final class ServoChannel {
    private enum Mode { STOPPED, POWER, POWER_READY, POSITION, POSITION_READY, PULSE }
    final CRServo cr;
    final Servo positional;
    final Object controller;
    final int port;
    private Mode mode = Mode.STOPPED;
    private double command, rest, output = Double.NaN;
    private boolean requireRpm;
    private ReadyTransfer pulse;
    private String message = "Stopped";

    ServoChannel(CRServo servo) {
        cr = servo; positional = null; controller = servo.getController(); port = servo.getPortNumber();
    }
    ServoChannel(Servo servo) {
        cr = null; positional = servo; controller = servo.getController(); port = servo.getPortNumber();
    }
    boolean matches(Object parent, int number) { return controller == parent && port == number; }
    boolean needsRpm() { return mode == Mode.POWER_READY || mode == Mode.POSITION_READY
            || (mode == Mode.PULSE && pulse != null && pulse.active() && requireRpm); }

    void power(double value, boolean gated) {
        if (cr == null || !Double.isFinite(value) || Math.abs(value) > 1) {
            fail(cr == null ? "Use a Continuous Rotation Servo" : "Power must be from -1 to 1"); return;
        }
        Mode next = gated && value != 0 ? Mode.POWER_READY : Mode.POWER;
        if (mode == next && command == value) return;
        stop("New command"); pulse = null;
        command = value; mode = next;
        crWrite(gated ? 0 : value, true);
        message = value == 0 ? "Stopped" : gated ? "Waiting for steady RPM" : "Running";
    }
    void position(double value, double fallback, boolean gated) {
        if (positional == null || !positionValid(value) || !positionValid(fallback)) {
            fail(positional == null ? "Use a standard position servo" : "Positions must be from 0 to 1"); return;
        }
        Mode next = gated ? Mode.POSITION_READY : Mode.POSITION;
        if (mode == next && command == value && rest == fallback) return;
        stop("New command"); pulse = null;
        command = value; rest = fallback; mode = next;
        positionWrite(gated ? rest : command, true);
        message = gated ? "Waiting for steady RPM" : "Position commanded";
    }
    ReadyTransfer pulse(double power, double runMs, double timeoutMs, boolean gated, double now) {
        stop("New pulse"); pulse = null;
        String error = ReadyTransfer.inputError(power, runMs, timeoutMs);
        if (cr == null || !error.isEmpty()) {
            fail(cr == null ? "Use a Continuous Rotation Servo" : error); return null;
        }
        requireRpm = gated;
        pulse = new ReadyTransfer(cr, power, runMs, timeoutMs, now);
        output = 0; mode = Mode.PULSE; message = gated ? "Waiting for steady RPM" : "Pulse starting";
        return pulse;
    }
    void update(double now, RpmGuard guard, boolean rpmHeld) {
        if (mode == Mode.POWER_READY || mode == Mode.POSITION_READY) {
            if (!rpmHeld) { stop("RPM hold stopped or faulted"); return; }
            if (mode == Mode.POWER_READY) crWrite(guard.ready() ? command : 0, false);
            else positionWrite(guard.ready() ? command : rest, false);
            message = guard.ready() ? "RPM ready: active" : guard.reason();
        } else if (mode == Mode.PULSE && pulse != null) {
            boolean reset = pulse.update(now, !requireRpm || guard.ready(), !requireRpm || rpmHeld);
            if (reset && requireRpm) guard.reset();
            message = pulse.status();
        }
    }
    boolean pulseActive(ReadyTransfer expected) { return pulse == expected && expected != null && expected.active(); }
    void finish(ReadyTransfer expected) { if (pulse == expected && expected != null) expected.stop("Pulse interrupted"); }
    boolean ok() { return mode == Mode.PULSE && pulse != null && pulse.complete(); }
    String status() { return mode == Mode.PULSE && pulse != null ? pulse.status() : message; }
    void fail(String error) { stop(error); pulse = null; mode = Mode.STOPPED; message = error; }
    void stop(String reason) {
        try {
            if (pulse != null) pulse.stop(reason);
            if (cr != null) crWrite(0, true);
            else if (mode == Mode.POSITION_READY) positionWrite(rest, true);
        } finally {
            // Retain a completed pulse's result until the next command.
            if (pulse == null || !pulse.complete()) { mode = Mode.STOPPED; message = reason; }
        }
    }
    private void crWrite(double value, boolean force) {
        if (force || value != output) { cr.setPower(value); output = value; }
    }
    private void positionWrite(double value, boolean force) {
        if (force || value != output) { positional.setPosition(value); output = value; }
    }
    private static boolean positionValid(double value) { return Double.isFinite(value) && value >= 0 && value <= 1; }
}
