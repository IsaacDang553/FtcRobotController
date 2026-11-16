package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.List;
import java.util.Set;
import java.util.TreeSet;

/**
 * FTC SDK 12, standalone. Lists configured DC motor names, ports, controller
 * connection information, configured motor types and encoder counts.
 * This OpMode never commands motor power, direction, run mode or encoder resets.
 *
 * Works in INIT and after START. UP/DOWN selects a motor detail page. Y takes a
 * new local encoder baseline for all motors; it does not reset motor encoders.
 * The configured motor type is not proof of the physical motor or gearbox.
 * Direction/mode are the current SDK state, not recovered settings from a
 * previous Blocks OpMode. Obtain that OpMode's Java view for its actual setup.
 */
@Disabled
@TeleOp(name = "Robot - Hardware Inventory", group = "Preparation")
public class HardwareInventory extends LinearOpMode {
    private static final class Entry {
        final DcMotor motor;
        final String names;
        final String driveRole;
        Integer baseline;
        Entry(DcMotor motor, Set<String> configuredNames) {
            this.motor = motor;
            names = configuredNames.isEmpty() ? "(unnamed)" : new TreeSet<>(configuredNames).toString();
            driveRole = driveRole(configuredNames);
            snapshot();
        }
        void snapshot() {
            try { baseline = motor.getCurrentPosition(); } catch (RuntimeException ignored) { baseline = null; }
        }
    }

    static String driveRole(Set<String> names) {
        String found = null;
        String[] configured = {"frontRight", "backRight", "backLeft", "frontLeft"};
        String[] physical = {"frontLeft", "backLeft", "frontRight", "backRight"};
        for (int i = 0; i < configured.length; i++) if (names.contains(configured[i])) {
            if (found != null) return "multiple drive names: verify configuration";
            found = physical[i];
        }
        return found == null ? "not a mapped drive motor" : found;
    }

    @Override public void runOpMode() throws InterruptedException {
        List<Entry> entries = new ArrayList<>();
        for (DcMotor motor : hardwareMap.getAll(DcMotor.class))
            entries.add(new Entry(motor, hardwareMap.getNamesOf(motor)));
        Collections.sort(entries, new Comparator<Entry>() {
            @Override public int compare(Entry a, Entry b) { return a.names.compareToIgnoreCase(b.names); }
        });
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);
        int page = 0;
        boolean oldUp = false, oldDown = false, oldY = false;
        telemetry.setMsTransmissionInterval(150);
        while (!isStopRequested()) {
            // Refresh reads if a preceding OpMode left a hub in MANUAL bulk caching.
            for (LynxModule hub : hubs) hub.clearBulkCache();
            if (!entries.isEmpty()) {
                if (gamepad1.dpad_up && !oldUp) page = (page + entries.size() - 1) % entries.size();
                if (gamepad1.dpad_down && !oldDown) page = (page + 1) % entries.size();
            }
            if (gamepad1.y && !oldY) for (Entry e : entries) e.snapshot();
            oldUp = gamepad1.dpad_up; oldDown = gamepad1.dpad_down; oldY = gamepad1.y;
            telemetry.addLine("HARDWARE INVENTORY: no motor commands.");
            telemetry.addLine("UP/DOWN = motor page. Y = snapshot local count baselines.");
            telemetry.addData("Configured DC motors", entries.size());
            if (entries.isEmpty()) telemetry.addLine("No configured DC motors found; check the active robot configuration.");
            for (int i = 0; i < entries.size(); i++) {
                Entry e = entries.get(i);
                telemetry.addData("Motor " + (i + 1), "%s | port %d", e.names, e.motor.getPortNumber());
            }
            if (!entries.isEmpty()) {
                Entry e = entries.get(page);
                telemetry.addData("DETAIL PAGE", "%d of %d: %s", page + 1, entries.size(), e.names);
                telemetry.addData("Physical drive role in corrected code", e.driveRole);
                telemetry.addData("Motor port", e.motor.getPortNumber());
                telemetry.addData("Controller connection", e.motor.getController().getConnectionInfo());
                telemetry.addData("Motor connection", e.motor.getConnectionInfo());
                telemetry.addData("Configured motor type", e.motor.getMotorType().getName());
                telemetry.addData("Configured ticks/rev / max RPM", "%.2f / %.1f",
                        e.motor.getMotorType().getTicksPerRev(), e.motor.getMotorType().getMaxRPM());
                telemetry.addData("SDK direction / mode", "%s / %s", e.motor.getDirection(), e.motor.getMode());
                telemetry.addData("Reported power", "%.3f", e.motor.getPower());
                try {
                    int position = e.motor.getCurrentPosition();
                    telemetry.addData("Encoder count / delta", "%d / %s", position,
                            e.baseline == null ? "baseline unavailable" : Integer.toString(position - e.baseline));
                } catch (RuntimeException err) { telemetry.addData("Encoder read error", err.toString()); }
                telemetry.addLine("Type/CPR are configuration data. Check the actual motor and gearbox label.");
            }
            telemetry.update(); sleep(60);
        }
    }
}
