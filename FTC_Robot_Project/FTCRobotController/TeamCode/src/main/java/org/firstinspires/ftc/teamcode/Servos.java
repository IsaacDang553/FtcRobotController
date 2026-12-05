package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.ServoBlocks;

/** General servo statement blocks and Boolean/text values for standard FTC control blocks. */
@SuppressWarnings("unused")
public final class Servos {
    private Servos() { }

    @ExportToBlocks(tooltip = "Run a named continuous-rotation servo until stopped. No RPM condition.",
            parameterLabels = {"CR servo name", "Power (-1 to 1)"})
    public static void power(String name, double power) { ServoBlocks.power(name, power, false); }

    @ExportToBlocks(tooltip = "Arm a CR servo with live RPM monitoring. Pause whenever RPM is not steadily ready.",
            comment = "Start RPM hold first. Returns immediately; monitoring continues while other blocks run.",
            parameterLabels = {"CR servo name", "Power (-1 to 1)"})
    public static void powerReady(String name, double power) { ServoBlocks.power(name, power, true); }

    @ExportToBlocks(tooltip = "Run a timed CR-servo pulse, then stop. Optionally wait/pause for steady RPM and recover afterward.",
            comment = "This block waits until completion or timeout. Read Servos.ok(name) afterward.",
            parameterLabels = {"CR servo name", "Power (-1 to 1)", "Powered time (ms)", "Total timeout (ms)", "Require steady RPM"})
    public static void pulse(String name, double power, double poweredMs, double timeoutMs, boolean requireRpm) {
        ServoBlocks.pulse(name, power, poweredMs, timeoutMs, requireRpm);
    }

    @ExportToBlocks(tooltip = "Command a named standard position servo to a position from 0 to 1. Returns immediately.",
            parameterLabels = {"Position servo name", "Position (0 to 1)"})
    public static void position(String name, double position) { ServoBlocks.position(name, position, position, false); }

    @ExportToBlocks(tooltip = "Use the active position only while RPM is steadily ready; otherwise command the rest position.",
            comment = "Start RPM hold first. Both positions must be measured on your mechanism. Returns immediately.",
            parameterLabels = {"Position servo name", "Active position (0 to 1)", "Rest position (0 to 1)"})
    public static void positionReady(String name, double active, double rest) { ServoBlocks.position(name, active, rest, true); }

    @ExportToBlocks(tooltip = "Stop a CR servo or return an RPM-gated position servo to its rest position.",
            comment = "An ordinary position command keeps its last target; a standard servo has no measured-position stop.",
            parameterLabels = {"Servo name"})
    public static void stop(String name) { ServoBlocks.stop(name); }

    @ExportToBlocks(tooltip = "Stop all servos owned by these blocks; gated position servos return to rest.")
    public static void stopAll() { ServoBlocks.stopAll(); }

    @ExportToBlocks(tooltip = "Boolean: held RPM is in tolerance and stable across fresh samples. Use in IF or WHILE.")
    public static boolean ready() { return ServoBlocks.ready(); }

    @ExportToBlocks(tooltip = "Boolean: the named servo's last timed pulse completed. Does not detect a ball or a made shot.",
            parameterLabels = {"Servo name"})
    public static boolean ok(String name) { return ServoBlocks.ok(name); }

    @ExportToBlocks(tooltip = "Text: named servo status or input/hardware error. Connect to telemetry.",
            parameterLabels = {"Servo name"})
    public static String status(String name) { return ServoBlocks.status(name); }
}
