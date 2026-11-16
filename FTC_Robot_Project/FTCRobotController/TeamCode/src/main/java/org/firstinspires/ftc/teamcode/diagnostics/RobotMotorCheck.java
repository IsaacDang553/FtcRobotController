package org.firstinspires.ftc.teamcode.diagnostics;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/**
 * Standalone FTC SDK drive-motor and encoder check. No Road Runner required.
 * Put this file beside RobotImuCheck.java in your TeamCode package.
 *
 * Support the chassis securely with all four drive wheels clear of the floor.
 * The open forks are FRONT. Connect the gamepad to the Driver Hub as User 1.
 * Select TeleOp -> Robot - Motor Check, then INIT and START.
 * Release all four face buttons after START before testing.
 *
 * Hold exactly ONE button: X=frontLeft, Y=frontRight, B=backRight, A=backLeft.
 * A wheel runs at +15% while its button is held, with no time limit.
 * Releasing the button stops it. Release ALL face buttons before another test.
 * Multiple buttons or switching directly between buttons stops and locks out
 * power until all four buttons are released. STOP commands all mapped motors off.
 *
 * Corrected physical positions, retaining the current configuration names:
 * FL=Expansion 3/config frontRight; FR=Control 1/config backLeft;
 * BR=Control 0/config frontLeft; BL=Expansion 2/config backRight.
 * Labels mean physical positions, not the legacy Hub configuration names.
 * Existing direction settings are carried with their hardware connections:
 * physical backRight REVERSE; the other three physical wheels FORWARD.
 * Retest physical wheel rotation;
 * the SDK direction label alone does not mean physical forward or backward.
 * Record which wheel actually moves and whether it would drive toward the open forks
 * or toward the green-wheel end. For forward rotation, the TOP of the wheel
 * moves toward the open forks; the BOTTOM moves toward the robot's rear.
 * Final drive direction settings are chosen from those observations.
 *
 * Position is the SDK motor-encoder count in this test's direction setting.
 * Delta is the change since the latest button test began, shown for ALL wheels
 * so a different wheel's encoder changing is visible. No encoder is reset.
 * A spinning wheel with no count change needs its encoder connection checked.
 * These test directions do not configure Road Runner's separate encoder wrappers.
 */
@Disabled
@TeleOp(name = "Robot - Motor Check", group = "Team")
public class RobotMotorCheck extends LinearOpMode {
    private static final double TEST_POWER = 0.15;
    private static final DcMotorSimple.Direction FRONT_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction FRONT_RIGHT_DIRECTION = DcMotorSimple.Direction.FORWARD;
    private static final DcMotorSimple.Direction BACK_RIGHT_DIRECTION = DcMotorSimple.Direction.REVERSE;
    private static final DcMotorSimple.Direction BACK_LEFT_DIRECTION = DcMotorSimple.Direction.FORWARD;

    // Order matches the face buttons X, Y, B, A.
    private static final String[] NAMES = {
            "frontLeft", "frontRight", "backRight", "backLeft"
    };
    // Face-button order: physical FL, FR, BR, BL.
    private static final String[] HARDWARE_NAMES = {
            "frontRight", "backLeft", "frontLeft", "backRight"
    };
    private static final String[] CONNECTIONS = {
            "Expansion 3", "Control 1", "Control 0", "Expansion 2"
    };
    private static final DcMotorSimple.Direction[] DIRECTIONS = {
            FRONT_LEFT_DIRECTION, FRONT_RIGHT_DIRECTION,
            BACK_RIGHT_DIRECTION, BACK_LEFT_DIRECTION
    };

    private final DcMotorEx[] motors = new DcMotorEx[4];
    private final int[] baseline = new int[4];

    @Override
    public void runOpMode() throws InterruptedException {
        try {
            StringBuilder missing = new StringBuilder();
            for (int i = 0; i < motors.length; i++) {
                motors[i] = hardwareMap.tryGet(DcMotorEx.class, HARDWARE_NAMES[i]);
                if (motors[i] == null) {
                    missing.append(NAMES[i]).append(" (config ").append(HARDWARE_NAMES[i]).append(") ");
                    continue;
                }
                motors[i].setPower(0);
                motors[i].setDirection(DIRECTIONS[i]);
                motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
                motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
            }
            telemetry.setMsTransmissionInterval(100);
            if (missing.length() > 0) {
                while (!isStopRequested()) {
                    telemetry.addData("Missing motor configuration", missing.toString());
                    telemetry.addLine("No test power. Press STOP and correct the active configuration.");
                    telemetry.update();
                    sleep(50);
                }
                return;
            }

            takeBaseline();
            while (opModeInInit()) {
                telemetry.addLine("SUPPORT ROBOT: all drive wheels clear of the floor.");
                telemetry.addLine("Front = open forks. INIT does not command movement.");
                telemetry.addLine("START, release X/Y/B/A, then hold ONE button.");
                showEncoders();
                telemetry.update();
                sleep(20);
            }
            waitForStart();
            if (isStopRequested()) return;

            takeBaseline();
            HoldGate gate = new HoldGate();
            int seenSequence = 0;
            while (opModeIsActive()) {
                int mask = (gamepad1.x ? 1 : 0) | (gamepad1.y ? 2 : 0)
                        | (gamepad1.b ? 4 : 0) | (gamepad1.a ? 8 : 0);
                int active = gate.update(mask);
                if (gate.sequence != seenSequence) {
                    takeBaseline();
                    seenSequence = gate.sequence;
                }
                for (int i = 0; i < motors.length; i++) {
                    motors[i].setPower(i == active ? TEST_POWER : 0);
                }

                telemetry.addLine("Front = open forks. Wheels must stay off the floor.");
                telemetry.addLine("Hold ONE: X=frontLeft  Y=frontRight  B=backRight  A=backLeft");
                telemetry.addLine("15% power WHILE HELD. Release to stop; release ALL between tests.");
                telemetry.addData("Status", active >= 0 ? "RUNNING " + NAMES[active]
                        : mask != 0 ? "STOPPED: release ALL X/Y/B/A buttons"
                          : "READY: hold one button");
                telemetry.addData("Last test", gate.lastMotor < 0 ? "none" : NAMES[gate.lastMotor]);
                showEncoders();
                telemetry.update();
                sleep(20);
            }
        } finally {
            // Attempt every mapped motor even if one device reports an error.
            for (int i = 0; i < motors.length; i++) {
                if (motors[i] == null) continue;
                try {
                    motors[i].setPower(0);
                } catch (RuntimeException e) {
                    telemetry.addData("Stop error: " + NAMES[i], e.toString());
                }
            }
        }
    }

    private void takeBaseline() {
        for (int i = 0; i < motors.length; i++) baseline[i] = motors[i].getCurrentPosition();
    }

    private void showEncoders() {
        telemetry.addLine("CORRECTED WHEEL MAP: labels are physical positions.");
        telemetry.addData("Rear settings", "A/backLeft %s | B/backRight %s",
                BACK_LEFT_DIRECTION, BACK_RIGHT_DIRECTION);
        for (int i = 0; i < motors.length; i++) {
            int position = motors[i].getCurrentPosition();
            telemetry.addData(NAMES[i], "%s | config %s | %s | pos %d | delta %+d",
                    CONNECTIONS[i], HARDWARE_NAMES[i], DIRECTIONS[i], position, position - baseline[i]);
        }
    }

    /** Hold-to-run selection, kept independent of SDK hardware for checks. */
    static final class HoldGate {
        private boolean armed;
        private int activeMotor = -1;
        int lastMotor = -1;
        int sequence;

        int update(int mask) {
            if (mask == 0) {
                armed = true;
                activeMotor = -1;
                return -1;
            }
            if ((mask & ~15) != 0 || (mask & (mask - 1)) != 0) {
                armed = false;
                activeMotor = -1;
                return -1;
            }
            int requested = Integer.numberOfTrailingZeros(mask);
            if (activeMotor >= 0) {
                if (requested != activeMotor) {
                    armed = false;
                    activeMotor = -1;
                }
                return activeMotor;
            }
            if (armed) {
                armed = false;
                activeMotor = requested;
                lastMotor = requested;
                sequence++;
            }
            return activeMotor;
        }
    }
}
