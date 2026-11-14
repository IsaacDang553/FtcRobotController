package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.configuration.LynxConstants;

import java.util.ArrayList;
import java.util.List;

/** Reads the pod encoder ports directly, independently of the motor configuration. */
final class OdometryPods {
    private static final int FORWARD_PORT = 1;
    private static final int SIDEWAYS_PORT = 3;

    // Use -1 to select the only external hub.
    private static final int EXPANSION_HUB_ADDRESS = -1;

    private final LynxModule control;
    private final LynxModule expansion;

    OdometryPods(HardwareMap hardwareMap) {
        LynxModule controlHub = null;
        LynxModule expansionHub = null;
        int expansionMatches = 0;
        List<Integer> hubAddresses = new ArrayList<>();
        for (LynxModule hub : hardwareMap.getAll(LynxModule.class)) {
            int address = hub.getModuleAddress();
            hubAddresses.add(address);
            if (address == LynxConstants.CH_EMBEDDED_MODULE_ADDRESS) {
                controlHub = hub;
            } else if (EXPANSION_HUB_ADDRESS < 0 || address == EXPANSION_HUB_ADDRESS) {
                expansionHub = hub;
                expansionMatches++;
            }
        }
        if (controlHub == null || expansionMatches != 1) {
            throw new IllegalStateException(
                    "Expected a Control Hub and one matching Expansion Hub. Detected " + hubAddresses);
        }
        control = controlHub;
        expansion = expansionHub;
    }

    Reading read() {
        LynxModule.BulkData forwardData = expansion.getBulkData();
        LynxModule.BulkData sidewaysData = control.getBulkData();
        if (forwardData.isFake() || sidewaysData.isFake()) {
            String hubs = forwardData.isFake() ? "Expansion Hub" : "Control Hub";
            if (forwardData.isFake() && sidewaysData.isFake()) {
                hubs = "Expansion Hub and Control Hub";
            }
            throw new IllegalStateException("Odometry encoder read failed on " + hubs + ".");
        }
        return new Reading(forwardData.getMotorCurrentPosition(FORWARD_PORT),
                sidewaysData.getMotorCurrentPosition(SIDEWAYS_PORT));
    }

    static final class Reading {
        final int forwardTicks;
        final int sidewaysTicks;

        private Reading(int forwardTicks, int sidewaysTicks) {
            this.forwardTicks = forwardTicks;
            this.sidewaysTicks = sidewaysTicks;
        }
    }
}
