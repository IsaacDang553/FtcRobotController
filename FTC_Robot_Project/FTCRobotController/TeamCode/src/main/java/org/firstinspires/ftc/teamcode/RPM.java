package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.teamcode.advanced.FlywheelBlocks;

/** Flywheel controls and telemetry in FTC Blocks. */
public final class RPM {
    private RPM() {
    }

    @ExportToBlocks(tooltip="Experimental voltage-compensated 2250 RPM hold. Call after START before any RPM Block; false selects legacy. Check return. No automatic feeding.",parameterLabels={"Use model"})
    public static boolean useVoltageCompensatedHold(boolean enabled){return FlywheelBlocks.useVoltageCompensatedHold(enabled);}

    @ExportToBlocks(
            tooltip = "Start holding a flywheel RPM and continue to the next block. Use 0 to stop.",
            comment = "Call after wait for start. The speed stays selected while other blocks run.",
            parameterLabels = {"Target RPM"}
    )
    public static void setFlywheelRpm(double rpm) {
        FlywheelBlocks.setFlywheelRpm(rpm);
    }

    @ExportToBlocks(
            tooltip = "Continuously regulate launcher RPM. Allowed Extra RPM selects the READY tolerance, limited to 10% at low RPM; it is not a hard speed cap.",
            comment = "Call after wait for start. The target stays active as other blocks run. Target RPM 0 stops.",
            parameterLabels = {"Target RPM", "Allowed Extra RPM"}
    )
    public static void holdFlywheelRpm(double rpm, double extraRpm) {
        FlywheelBlocks.holdFlywheelRpm(rpm, extraRpm);
    }

    @ExportToBlocks(
            tooltip = "Toggle a preset RPM on a new button press. The stop input turns the wheel off.",
            comment = "Place this in the active TeleOp loop. Connect the toggle and stop gamepad buttons.",
            parameterLabels = {"Preset RPM", "Toggle pressed", "Stop pressed"}
    )
    public static void updateFlywheelToggle(double rpm, boolean togglePressed, boolean stopPressed) {
        FlywheelBlocks.updateFlywheelToggle(rpm, togglePressed, stopPressed);
    }

    @ExportToBlocks(tooltip = "Report whether the wheel is settled at its target RPM.")
    public static boolean flywheelReady() {
        return FlywheelBlocks.flywheelReady();
    }

    @ExportToBlocks(
            tooltip = "Display target and actual RPM, the ready range, and the RPM shot cue.",
            comment = "Use near the end of the active loop. This block refreshes Driver Station telemetry."
    )
    public static void showRpm() {
        FlywheelBlocks.showFlywheelShotTelemetry();
    }

    @ExportToBlocks(
            tooltip = "Wait for the current RPM target. Return false and stop the wheel on timeout.",
            comment = "Set a target with holdFlywheelRpm or setFlywheelRpm before calling this block.",
            parameterLabels = {"Timeout (seconds)"}
    )
    public static boolean waitForFlywheel(double timeoutSeconds) {
        return FlywheelBlocks.waitForFlywheel(timeoutSeconds);
    }

    @ExportToBlocks(
            tooltip = "Request one configured feeder cycle. Return true when the request is accepted.",
            comment = "Use one call per button press. Requires settled RPM and a staged ball if a sensor is configured."
    )
    public static boolean tryFeedOneBall() {
        return FlywheelBlocks.tryFeedOneBall();
    }
}
