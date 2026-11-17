package org.firstinspires.ftc.teamcode.advanced;

/** A held button issues one toggle. Require a release if it was held on entry. */
final class FlywheelToggle {
    private boolean lastPressed = true;
    private boolean enabled;

    boolean update(boolean pressed, boolean stopPressed) {
        if (stopPressed) {
            enabled = false;
        } else if (pressed && !lastPressed) {
            enabled = !enabled;
        }
        lastPressed = pressed;
        return enabled;
    }
}
