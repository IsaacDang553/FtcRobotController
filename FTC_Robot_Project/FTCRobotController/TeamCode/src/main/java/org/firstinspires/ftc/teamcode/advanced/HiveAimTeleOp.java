package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Gamepad;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;
import org.firstinspires.ftc.teamcode.MecanumDrive;
import java.util.Locale;

/** Camera-guided yaw and calibrated/modelled automatic RPM for stationary shots. */
@TeleOp(name = "Hive - Aim and Shoot", group = "Advanced")
public final class HiveAimTeleOp extends LinearOpMode {
    @Override public void runOpMode() throws InterruptedException {
        MecanumDrive drive = null;
        HiveAim aim = null;
        FlywheelShooter shooter = null;
        HiveShotCoordinator shots = null;
        try {
            boolean blue = HiveAimSettings.BLUE_ALLIANCE;
            boolean auto = HiveShotSettings.AUTO_RPM;
            double drivePower = HiveAimSettings.DRIVE_POWER, slowPower = HiveAimSettings.SLOW_POWER;
            double step = HiveAimSettings.RPM_STEP, manualRpm = HiveAimSettings.START_RPM, rpmTrim = 0;
            double trimLimit = HiveShotSettings.AUTO_TRIM_LIMIT_RPM;
            if (!HiveAim.finite(drivePower, slowPower, step, manualRpm, trimLimit) || slowPower <= 0
                    || drivePower < slowPower || drivePower > 1 || step <= 0 || trimLimit < 0)
                throw new IllegalArgumentException("Check Hive drive power/RPM settings");
            drive = new MecanumDrive(hardwareMap, new Pose2d(0, 0, 0), true);
            aim = HiveAim.open(hardwareMap, blue);
            shooter = FlywheelShooter.open(hardwareMap, HiveAimSettings.ENABLE_FEEDER);
            shooter.setRampRate(HiveShotSettings.HIVE_RAMP_RPM_PER_SECOND);
            shooter.setRecoveryAssist(HiveShotSettings.HIVE_RECOVERY_ASSIST);
            shots = new HiveShotCoordinator(AppUtil.ROBOT_DATA_DIR, aim.fingerprint());
            if (manualRpm < shots.model.minRpm || manualRpm > shots.model.maxRpm)
                throw new IllegalArgumentException("START_RPM is outside shot limits");
            HiveShotModel.Target target = new HiveShotModel.Target();
            telemetry.setMsTransmissionInterval(100);
            Gamepad pad = gamepad1; pad.resetEdgeDetection();
            while (opModeInInit() && !pad.back) {
                if (pad.dpadLeftWasPressed()) blue = true;
                if (pad.dpadRightWasPressed()) blue = false;
                aim.selectAlliance(blue);
                drive.updatePoseEstimate(); aim.sample(System.nanoTime(), drive.localizer.getPose());
                drive.setDrivePowers(MotionFollower.STOPPED);
                telemetry.addData("Alliance", "%s | D-pad left BLUE / right RED", blue ? "BLUE" : "RED");
                telemetry.addData("Camera", aim.cameraState());
                telemetry.addData("CELL", aim.cluster().isEmpty() ? aim.trackingState() : aim.cluster());
                telemetry.addData("Mount", aim.mountConfirmed ? "Confirmed" : "Set geometry and MOUNT_CONFIRMED=true");
                telemetry.addData("Physics", "Exit angle %s deg | release height %s in", number(aim.launchAngle), number(aim.launcherHeight));
                telemetry.addLine("G1 LB aim | X flywheel | B off | Y save known make | A shot | BACK exit");
                telemetry.addLine("Right-stick click AUTO/MANUAL while off | D-pad up/down RPM or auto trim");
                telemetry.update(); sleep(20);
            }
            if (isStopRequested() || pad.back) return;
            waitForStart(); pad.resetEdgeDetection();
            FlywheelToggle spinToggle = new FlywheelToggle();
            String action = "Save the successful wall shot with Y";
            while (opModeIsActive() && !pad.back) {
                long nowNs = System.nanoTime(); double now = nowNs * 1e-9;
                PoseVelocity2d velocity = drive.updatePoseEstimate(); Pose2d pose = drive.localizer.getPose();
                if (!MotionFollower.valid(pose, velocity)) throw new IllegalStateException("Odometry/IMU unavailable");
                Vector2d stick = new Vector2d(shape(-pad.left_stick_y), shape(-pad.left_stick_x));
                double turnStick = shape(-pad.right_stick_x);
                boolean neutral = stick.norm() == 0 && turnStick == 0;
                boolean aimHeld = pad.left_bumper && turnStick == 0;
                boolean spin = spinToggle.update(pad.x, pad.b);
                boolean fire = pad.aWasPressed(), save = pad.yWasPressed();
                boolean mode = pad.rightStickButtonWasPressed();
                boolean up = pad.dpadUpWasPressed(), down = pad.dpadDownWasPressed();
                if (mode) {
                    if (!spin && !shooter.feeding()) { auto = !auto; rpmTrim = 0; target.reset(); action = auto ? "AUTO RPM" : "MANUAL RPM"; }
                    else action = "Turn flywheel off to change RPM mode";
                }
                aim.sample(nowNs, pose);
                boolean hasAnchor = shots.totalPointCount() > 0;
                if (!shooter.feeding() && up != down) {
                    if (auto && hasAnchor) rpmTrim = Math.max(-trimLimit, Math.min(trimLimit, rpmTrim + (up ? step : -step)));
                    else manualRpm = Math.max(shots.model.minRpm, Math.min(shots.model.maxRpm, manualRpm + (up ? step : -step)));
                }
                HiveShotModel.Solution solution = shots.solution(aim, auto, manualRpm, rpmTrim);
                // Before the first reference, allow the known base RPM to spin for
                // calibration. Automatic feeding still needs a valid solution.
                boolean baseSpin = !auto || !hasAnchor;
                double wanted = solution.valid ? solution.rpm : baseSpin ? manualRpm : Double.NaN;
                // Pre-spin from a fresh feasible pose while target/heading settle;
                // the separate readiness gate still requires stable vision.
                boolean validTarget = solution.valid && Double.isFinite(aim.range()) || baseSpin;
                double commandRpm = target.update(now, wanted, validTarget,
                        shots.still(velocity, neutral) && aim.stable(), shooter.feeding());
                if (commandRpm > 0) commandRpm = Math.max(shots.model.minRpm, Math.min(shots.model.maxRpm, commandRpm));
                aim.steer(now, velocity.angVel, aimHeld, solution.yawTrim, solution.aimTolerance);

                if (save) {
                    if (!aimHeld && !spin && !shooter.feeding()) {
                        action = shots.saveReference(aim, velocity, neutral, commandRpm > 0 ? commandRpm : manualRpm);
                        if (action.endsWith("saved")) { rpmTrim = 0; target.reset(); }
                        aim.steer(now, velocity.angVel, false, solution.yawTrim, solution.aimTolerance);
                        shots.record(now, action, aim, shooter, pose, velocity, commandRpm, rpmTrim, solution, "CALIBRATION");
                    } else action = "Release LB and turn flywheel off before saving a known make";
                }
                String before = shots.state(aim, velocity, neutral, aimHeld, spin, shots.rpmReady(shooter, solution, commandRpm),
                        shooter.feeding(), commandRpm, solution, now);
                boolean permit = before.equals(HiveShotCoordinator.READY) || before.equals("FEEDING");
                shooter.update(now, spin ? commandRpm : 0, permit && !pad.b, false);
                if (shooter.faulted()) {
                    action = shooter.status();
                    spinToggle.update(pad.x, true);
                    spin = false;
                    target.reset();
                }
                boolean available = shooter.validRpm(manualRpm);
                String state = !available || shooter.faulted() ? shooter.status()
                        : shots.state(aim, velocity, neutral, aimHeld, spin, shots.rpmReady(shooter, solution, commandRpm),
                                shooter.feeding(), commandRpm, solution, now);
                if (fire && !pad.b) {
                    if (state.equals(HiveShotCoordinator.READY)) {
                        if (shooter.canFeed()) {
                            shooter.update(now, commandRpm, true, true);
                            action = shooter.feeding() ? "Feed accepted" : "Feed blocked: staged ball/servo";
                        } else { shots.markManualShot(now); action = "Manual shot marked"; }
                    } else action = "Blocked: " + state;
                    shots.record(now, action, aim, shooter, pose, velocity, commandRpm, rpmTrim, solution, state);
                }
                if (pad.b) action = "Flywheel stopped";
                double speed = pad.right_bumper ? slowPower : drivePower;
                double turn = aimHeld ? aim.turn() : turnStick * speed;
                if (!opModeIsActive() || pad.back) break;
                drive.setDrivePowers(MotionFollower.limit(stick.times(speed), turn, speed));

                state = !available || shooter.faulted() ? shooter.status()
                        : shots.state(aim, velocity, neutral, aimHeld, spin, shots.rpmReady(shooter, solution, commandRpm),
                                shooter.feeding(), commandRpm, solution, now);
                telemetry.addData("CELL", aim.cluster().isEmpty() ? aim.trackingState() : aim.cluster());
                telemetry.addData("Range / side angle", "%s in / %s deg", number(aim.range()), number(aim.approachDegrees()));
                telemetry.addData("RPM mode", "%s | %s | trim %+.0f", auto ? "AUTO" : "MANUAL", solution.source, rpmTrim);
                telemetry.addData("Tolerance", "±%.0f RPM", shooter.toleranceRpm(commandRpm));
                telemetry.addData("Target RPM", "%.0f | %s", commandRpm, spin ? "ON" : "OFF");
                telemetry.addData("Actual RPM", "%.0f | %s", shooter.actualRpm(), shooter.rpmReady() ? "READY" : "WAIT");
                telemetry.addData("Shot", state.equals(HiveShotCoordinator.READY)
                        ? solution.source + " READY | " + (shooter.canFeed() ? "A feeds one" : "manual feed") : state);
                telemetry.addData("Action", action);
                if (!shots.logStatus().equals("Recording")) telemetry.addData("Log", shots.logStatus());
                shots.record(now, "SAMPLE", aim, shooter, pose, velocity, commandRpm, rpmTrim, solution, state);
                telemetry.update(); sleep(20);
            }
        } catch (IllegalArgumentException | IllegalStateException failure) {
            if (!isStopRequested()) { telemetry.addData("Stopped", failure.getMessage()); telemetry.update(); }
        } finally {
            try { if (drive != null) drive.setDrivePowers(MotionFollower.STOPPED); }
            finally {
                try { if (shooter != null) shooter.stop(); }
                finally {
                    try { if (aim != null) aim.close(); }
                    finally { if (shots != null) shots.close(); }
                }
            }
        }
    }
    private static String number(double v) { return Double.isFinite(v) ? String.format(Locale.US, "%.1f", v) : "--"; }
    private static double shape(double input) {
        double value = Math.abs(input);
        return value <= .06 ? 0 : Math.copySign((value - .06) / .94, input);
    }
}
