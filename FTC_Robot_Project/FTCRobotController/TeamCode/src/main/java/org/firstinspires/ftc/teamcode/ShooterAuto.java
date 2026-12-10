package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import org.firstinspires.ftc.robotcore.external.BlocksOpModeCompanion;
import org.firstinspires.ftc.robotcore.external.ExportToBlocks;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.advanced.AdvancedSettings;
import org.firstinspires.ftc.teamcode.advanced.FlywheelBlocks;
import org.firstinspires.ftc.teamcode.advanced.ServoBlocks;

/** The continuous-feed stage of the team's timed Blocks autonomous. */
public final class ShooterAuto extends BlocksOpModeCompanion {
    private static final double PARK_AT = 24.5;

    private ShooterAuto() { }

    @ExportToBlocks(
            tooltip = "Run intake, RPM hold and adaptive transfer until 24.5 s, then stop them and return to your parking blocks.",
            comment = "Call once after START. If other steps ran first, plug in seconds from the timer you reset at START.",
            parameterLabels = {"Transfer name", "Intake name", "Target RPM", "Tolerance RPM", "Maximum transfer power", "Seconds since START"},
            parameterDefaultValues = {"transfer", "testmotor1", "2250", "50", "1", "0"})
    public static void feedUntilPark(String transfer, String intake, double targetRpm, double toleranceRpm,
                                     double maxPower, double elapsedAtEntry) {
        LinearOpMode owner = linearOpMode;
        if (owner == null || !owner.opModeIsActive()) return;
        double deadline = seconds() + (PARK_AT - elapsedAtEntry);
        try {
            if (!Double.isFinite(elapsedAtEntry) || elapsedAtEntry < 0) {
                owner.telemetry.addData("Auto feed", "Check seconds since START");
                owner.telemetry.update();
                return;
            }
            if (seconds() >= deadline) return;
            boolean valid = targetRpm > 0 && targetRpm <= AdvancedSettings.MAX_WHEEL_RPM
                    && Double.isFinite(targetRpm) && Double.isFinite(toleranceRpm) && toleranceRpm > 0
                    && maxPower > 0 && maxPower <= 1;
            if (valid) {
                FlywheelBlocks.holdForAuto(targetRpm, toleranceRpm, deadline);
                if (!ServoBlocks.startAutoFeed(transfer, intake, maxPower, deadline)) {
                    FlywheelBlocks.finishAutoHold(owner);
                }
            } else {
                Transfer.stop();
                FlywheelBlocks.finishAutoHold(owner);
            }
            double nextTelemetry = 0;
            Telemetry.Item feedRow = null;
            while (owner.opModeIsActive() && !Thread.currentThread().isInterrupted()) {
                double now = seconds();
                if (now >= deadline) break;
                if (now >= nextTelemetry) {
                    if (feedRow != null) owner.telemetry.removeItem(feedRow);
                    feedRow = owner.telemetry.addData("Transfer", valid ? Transfer.status() : "Check RPM, tolerance and power");
                    RPM.showRpm();
                    nextTelemetry = now + .20;
                }
                double timeLeft = deadline - seconds();
                if (timeLeft <= 0) break;
                owner.sleep(Math.min(10L, (long) Math.ceil(timeLeft * 1000)));
            }
        } finally {
            // Release the flywheel even if stopping the transfer or intake fails.
            try {
                ServoBlocks.finishAutoFeed(owner);
            } finally {
                FlywheelBlocks.finishAutoHold(owner);
            }
        }
    }

    private static double seconds() { return System.nanoTime() * 1e-9; }
}
