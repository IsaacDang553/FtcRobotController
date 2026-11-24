package org.firstinspires.ftc.teamcode.advanced;

/** Schedules three feed attempts, each followed by measured RPM recovery. */
final class FlywheelBurst {
    private static final int SHOTS = 3;
    private static final double WAIT_SECONDS = 8;

    private boolean active;
    private boolean awaitingRecovery;
    private int id;
    private int completed;
    private double deadline;
    private String status = "Single shot";

    void start(double now) {
        id++;
        completed = 0;
        active = true;
        awaitingRecovery = false;
        deadline = now + WAIT_SECONDS;
        status = "Triple 0/3";
    }

    boolean canRequest(double now) {
        return active && !awaitingRecovery && now < deadline;
    }

    void accepted(double now) {
        if (active) {
            awaitingRecovery = true;
            deadline = now + WAIT_SECONDS;
        }
    }

    void recovered(double now) {
        if (active && awaitingRecovery) {
            completed++;
            awaitingRecovery = false;
            active = completed < SHOTS;
            deadline = now + WAIT_SECONDS;
            status = "Triple " + completed + "/3" + (active ? "" : " complete");
        }
    }

    void cancel(String reason) {
        if (active) {
            status = "Triple " + completed + "/3 | " + reason;
            active = awaitingRecovery = false;
        }
    }

    void check(double now) {
        if (active && now >= deadline) {
            cancel("timed out");
        }
    }

    boolean active() {
        return active;
    }

    int id() {
        return active ? id : 0;
    }

    int nextShot() {
        return completed + 1;
    }

    String status() {
        return status;
    }
}
