package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.FlywheelBlocks;
import org.firstinspires.ftc.teamcode.advanced.ServoBlocks;

/** Motor/CR-servo transfer controls that share the active RPM controller. */
@SuppressWarnings("unused") // The FTC SDK exposes these methods to Blocks through reflection.
public final class Transfer {
    private Transfer() { }

    @ExportToBlocks(
            tooltip = "Wait for held RPM, run the transfer motor or CR servo only while READY, then stop and wait for recovery.",
            comment = "Use after RPM hold. Time counts only while powered. This block waits until done or timeout; check Transfer.ok afterward.",
            parameterLabels = {"Transfer device name", "Power (-1 to 1)", "Powered time (ms)", "Total timeout (ms)"}
    )
    public static void feed(String servoName, double power, double runMilliseconds, double timeoutMilliseconds) {
        FlywheelBlocks.feedTransfer(servoName, power, runMilliseconds, timeoutMilliseconds);
    }

    @ExportToBlocks(tooltip = "Arm the transfer and return immediately. Feed pauses outside the active RPM tolerance (default +/-50 RPM) and resumes after steady recovery.",
            comment = "Start RPM hold first. Monitoring continues while other blocks run; do not also use native motor Power blocks on this device.",
            parameterLabels = {"Transfer device name", "Forward power (0 to 1)"})
    public static void powerReady(String name, double power) { ServoBlocks.transferPower(name, power, true); }

    @ExportToBlocks(tooltip = "Feed continuously after steady startup. Measure each RPM rebound and pace the transfer when recovery takes longer.",
            comment = "Allows brief predicted underspeed dips. Use Transfer.status for the measured low RPM and time back to band.",
            parameterLabels = {"Transfer device name", "Maximum forward power (0 to 1)"},
            parameterDefaultValues = {"transfer", "1"})
    public static void powerPredictive(String name, double power) { ServoBlocks.predictiveTransferPower(name, power); }

    @ExportToBlocks(tooltip = "Set transfer power. Forward power is always RPM-gated; negative reverse clearing can run without READY.",
            parameterLabels = {"Transfer device name", "Power (-1 to 1)"})
    public static void power(String name, double power) { ServoBlocks.transferPower(name, power, false); }

    @ExportToBlocks(tooltip = "Stop the last commanded transfer device and cancel an active feed request.")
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
