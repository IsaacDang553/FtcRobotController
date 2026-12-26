package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;

import org.firstinspires.ftc.teamcode.advanced.AdvancedSettings;

import java.util.List;
import java.util.Locale;

/** Pulses one launcher motor while reading both launcher encoder inputs. */
@com.qualcomm.robotcore.eventloop.opmode.Disabled // Superseded diagnostic; remove this annotation to restore.
@TeleOp(name = "Robot - Launcher Motor Test", group = "Diagnostics")
public final class LauncherMotorEncoderTest extends LinearOpMode {
    private static final String[] LAUNCHER_NAMES = {"launch1", "launch2"};
    private static final String[] DRIVE_NAMES = {"frontLeft", "backLeft", "frontRight", "backRight"};
    private static final double LOW_POWER = 0.15;
    private static final double HIGH_POWER = 0.20;
    private static final long PULSE_NANOS = 750_000_000L;

    @Override
    public void runOpMode() throws InterruptedException {
        DcMotor[] launchers = new DcMotor[LAUNCHER_NAMES.length];
        boolean[] canPulse = new boolean[launchers.length];
        String flywheelName = AdvancedSettings.FLYWHEEL_MOTOR.trim();
        for (int i = 0; i < launchers.length; i++) {
            launchers[i] = hardwareMap.tryGet(DcMotor.class, LAUNCHER_NAMES[i]);
            canPulse[i] = launchers[i] != null && !isDrivePort(launchers[i]);
            if (canPulse[i] && LAUNCHER_NAMES[i].equals(flywheelName)) {
                launchers[i].setDirection(AdvancedSettings.FLYWHEEL_DIRECTION);
            }
        }
        List<LynxModule> hubs = hardwareMap.getAll(LynxModule.class);

        int selected = launchers[0] == null && launchers[1] != null ? 1 : 0;
        double power = LOW_POWER;
        telemetry.setMsTransmissionInterval(70);
        showControls();
        showSelection(launchers, canPulse, selected, power);
        telemetry.update();
        waitForStart();
        if (!running()) {
            return;
        }

        int[] zero = readCounts(hubs, launchers);
        boolean lastLb = gamepad1.left_bumper;
        boolean lastY = gamepad1.y;
        String lastPulse = "Ready";

        while (running()) {
            boolean lb = gamepad1.left_bumper;
            boolean y = gamepad1.y;
            int[] counts = readCounts(hubs, launchers);
            if (!lb) {
                if (gamepad1.dpad_left) {
                    selected = 0;
                } else if (gamepad1.dpad_right) {
                    selected = 1;
                }
                if (gamepad1.dpad_down) {
                    power = LOW_POWER;
                } else if (gamepad1.dpad_up) {
                    power = HIGH_POWER;
                }
                if (y && !lastY) {
                    zero = counts.clone();
                }
            }

            if (lb && !lastLb) {
                if (canPulse[selected]) {
                    lastPulse = pulse(hubs, launchers, selected, power);
                    if (!running()) {
                        return;
                    }
                    counts = readCounts(hubs, launchers);
                } else {
                    lastPulse = LAUNCHER_NAMES[selected]
                            + (launchers[selected] == null ? " is missing from the active config"
                            : " shares a drive motor port");
                }
            }
            lastLb = lb;
            lastY = y;

            showControls();
            showSelection(launchers, canPulse, selected, power);
            showCounts(launchers, counts, zero);
            telemetry.addData("Last pulse", lastPulse);
            telemetry.update();
            sleep(20);
        }
    }

    private String pulse(List<LynxModule> hubs, DcMotor[] launchers, int selected, double power)
            throws InterruptedException {
        DcMotor motor = launchers[selected];
        DcMotor.RunMode previousMode = motor.getMode();
        int[] startCounts;
        long start;
        long end;
        try {
            motor.setPower(0);
            motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            startCounts = readCounts(hubs, launchers);
            if (!running() || !gamepad1.left_bumper) {
                return "Pulse canceled before power was applied";
            }
            start = System.nanoTime();
            motor.setPower(power);
            while (running() && gamepad1.left_bumper && System.nanoTime() - start < PULSE_NANOS) {
                int[] counts = readCounts(hubs, launchers);
                telemetry.addData("Powering", "%s at %.0f%%", LAUNCHER_NAMES[selected], power * 100);
                showCounts(launchers, counts, startCounts);
                telemetry.update();
                sleep(20);
            }
            end = System.nanoTime();
        } finally {
            motor.setPower(0);
            if (previousMode != DcMotor.RunMode.STOP_AND_RESET_ENCODER
                    && previousMode != DcMotor.RunMode.RUN_WITHOUT_ENCODER) {
                motor.setMode(previousMode);
            }
        }
        if (!running()) {
            return "Pulse canceled";
        }

        int[] finalCounts = readCounts(hubs, launchers);
        return String.format(Locale.US, "%s %.0f%% for %.2f s | launch1 %s | launch2 %s ticks",
                LAUNCHER_NAMES[selected], power * 100, (end - start) * 1e-9,
                deltaText(launchers, finalCounts, startCounts, 0),
                deltaText(launchers, finalCounts, startCounts, 1));
    }

    private boolean running() {
        return opModeIsActive() && !gamepad1.back;
    }

    private boolean isDrivePort(DcMotor motor) {
        for (String name : DRIVE_NAMES) {
            DcMotor drive = hardwareMap.tryGet(DcMotor.class, name);
            if (drive == motor || (drive != null && drive.getController() == motor.getController()
                    && drive.getPortNumber() == motor.getPortNumber())) {
                return true;
            }
        }
        return false;
    }

    private static int[] readCounts(List<LynxModule> hubs, DcMotor[] launchers) {
        for (LynxModule hub : hubs) {
            hub.clearBulkCache();
        }
        int[] counts = new int[launchers.length];
        for (int i = 0; i < launchers.length; i++) {
            if (launchers[i] != null) {
                counts[i] = launchers[i].getCurrentPosition();
            }
        }
        return counts;
    }

    private void showControls() {
        telemetry.addLine("D-pad left/right: launch1 / launch2. Down/up: 15% / 20%.");
        telemetry.addLine("Hold LB for one short pulse. Y zeros deltas. BACK stops.");
    }

    private void showSelection(DcMotor[] launchers, boolean[] canPulse, int selected, double power) {
        DcMotor motor = launchers[selected];
        telemetry.addData("Selected", "%s at %.0f%%", LAUNCHER_NAMES[selected], power * 100);
        if (motor == null) {
            telemetry.addData("Motor", "Missing from active configuration");
        } else {
            telemetry.addData("Hub / motor port", "%s / %d",
                    motor.getController().getConnectionInfo(), motor.getPortNumber());
            if (!canPulse[selected]) {
                telemetry.addLine("Selected motor shares a drive motor port.");
            }
        }
    }

    private void showCounts(DcMotor[] launchers, int[] counts, int[] zero) {
        for (int i = 0; i < launchers.length; i++) {
            if (launchers[i] == null) {
                telemetry.addData(LAUNCHER_NAMES[i], "Unavailable");
            } else {
                telemetry.addData(LAUNCHER_NAMES[i], "Count %d | Delta %+d", counts[i], counts[i] - zero[i]);
            }
        }
    }

    private static String deltaText(DcMotor[] launchers, int[] counts, int[] zero, int i) {
        return launchers[i] == null ? "unavailable" : String.format(Locale.US, "%+d", counts[i] - zero[i]);
    }
}
