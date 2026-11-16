package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;

import java.util.List;

/** Reads the two tracking wheels by hub and encoder port. Push the robot by hand. */
@Disabled
@TeleOp(name = "Robot - Odometry Pod Test", group = "Testing")
public class OdometryWheelTest extends LinearOpMode {
    private static final int FORWARD_PORT = 1;
    private static final int SIDEWAYS_PORT = 3;
    // Use -1 to select the only external hub. Set its address if there are several.
    private static final int EXPANSION_HUB_ADDRESS = -1;

    @Override
    public void runOpMode() throws InterruptedException {
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        LynxModule control = null;
        LynxModule expansion = null;
        int expansionMatches = 0;
        for (LynxModule hub : hubs) {
            int address = hub.getModuleAddress();
            if (address == LynxConstants.CH_EMBEDDED_MODULE_ADDRESS) {
                control = hub;
            } else if (EXPANSION_HUB_ADDRESS < 0 || address == EXPANSION_HUB_ADDRESS) {
                expansion = hub;
                expansionMatches++;
            }
        }

        if (control == null || expansionMatches != 1) {
            telemetry.addLine("Expected a Control Hub and one matching Expansion Hub.");
            for (LynxModule hub : hubs) {
                telemetry.addData("Detected hub address", hub.getModuleAddress());
            }
            if (expansionMatches > 1) {
                telemetry.addLine("Set EXPANSION_HUB_ADDRESS in this file to the hub with the forward pod.");
            } else if (expansionMatches == 0) {
                telemetry.addLine("Check that the Expansion Hub appears in the active robot configuration.");
            }
            telemetry.update();
            waitForStart();
            return;
        }

        telemetry.addData("Forward pod", "Expansion Hub %d / encoder %d", expansion.getModuleAddress(), FORWARD_PORT);
        telemetry.addData("Sideways pod", "Control Hub %d / encoder %d", control.getModuleAddress(), SIDEWAYS_PORT);
        telemetry.addLine("START while still. Push by hand. A zeros the displayed deltas.");
        telemetry.update();
        waitForStart();

        int forwardZero = 0;
        int sidewaysZero = 0;
        boolean haveBaseline = false;
        boolean previousA = false;
        while (opModeIsActive()) {
            LynxModule.BulkData forwardData = expansion.getBulkData();
            LynxModule.BulkData sidewaysData = control.getBulkData();
            boolean zeroPressed = gamepad1.a && !previousA;
            previousA = gamepad1.a;

            if (forwardData.isFake() || sidewaysData.isFake()) {
                telemetry.addData("Encoder read failed", "%s%s",
                        forwardData.isFake() ? "Expansion Hub " : "",
                        sidewaysData.isFake() ? "Control Hub" : "");
            } else {
                int forwardTicks = forwardData.getMotorCurrentPosition(FORWARD_PORT);
                int sidewaysTicks = sidewaysData.getMotorCurrentPosition(SIDEWAYS_PORT);
                if (!haveBaseline || zeroPressed) {
                    forwardZero = forwardTicks;
                    sidewaysZero = sidewaysTicks;
                    haveBaseline = true;
                }
                telemetry.addData("Forward raw / delta", "%d / %+d", forwardTicks, forwardTicks - forwardZero);
                telemetry.addData("Sideways raw / delta", "%d / %+d", sidewaysTicks, sidewaysTicks - sidewaysZero);
            }
            telemetry.addLine("A zeros the display. Push straight forward or sideways without turning.");
            telemetry.update();
            sleep(100);
        }
    }
}
