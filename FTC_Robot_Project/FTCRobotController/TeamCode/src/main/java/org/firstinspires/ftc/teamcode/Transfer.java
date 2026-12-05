package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.FlywheelBlocks;

/** Continuous-rotation transfer controls that share the active RPM controller. */
@SuppressWarnings("unused") // The FTC SDK exposes these methods to Blocks through reflection.
public final class Transfer {
    private Transfer() { }

    @ExportToBlocks(
            tooltip = "Wait for held RPM, run the CR servo only while READY, then stop and wait for recovery.",
            comment = "Use after RPM hold. Time counts only while powered. This block waits until done or timeout; check Transfer.ok afterward.",
            parameterLabels = {"CR servo name", "Power (-1 to 1)", "Powered time (ms)", "Total timeout (ms)"}
    )
    public static void feed(String servoName, double power, double runMilliseconds, double timeoutMilliseconds) {
        FlywheelBlocks.feedTransfer(servoName, power, runMilliseconds, timeoutMilliseconds);
    }

    @ExportToBlocks(tooltip = "Stop the transfer servo and cancel an active feed request.")
    public static void stop() {
        FlywheelBlocks.stopTransfer();
    }

    @ExportToBlocks(tooltip = "True when the last transfer pulse and RPM recovery completed. This does not count balls or confirm a made shot.")
    public static boolean ok() {
        return FlywheelBlocks.transferOk();
    }

    @ExportToBlocks(tooltip = "Return the transfer result or reason for waiting/stopping. Connect to telemetry if wanted.")
    public static String status() {
        return FlywheelBlocks.transferStatus();
    }
}
