package org.firstinspires.ftc.teamcode.tuning;

import com.qualcomm.robotcore.eventloop.opmode.Disabled;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.reflection.ReflectionConfig;
import com.acmerobotics.roadrunner.MotorFeedforward;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.ftc.DriveType;
import com.acmerobotics.roadrunner.ftc.DriveView;
import com.acmerobotics.roadrunner.ftc.EncoderGroup;
import com.acmerobotics.roadrunner.ftc.EncoderRef;
import com.acmerobotics.roadrunner.ftc.LynxQuadratureEncoderGroup;
import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.eventloop.opmode.OpModeManager;
import com.qualcomm.robotcore.eventloop.opmode.OpModeRegistrar;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.internal.opmode.OpModeMeta;
import org.firstinspires.ftc.teamcode.MecanumDrive;

import java.util.Arrays;
import java.util.Collections;

// START automatically rotates the robot. STOP ends and saves the log.
// Complete forward and lateral distance calibration first.
@Disabled // Enable after drive signs and distance scales have been verified.
public final class AngularRampLogger {
    private AngularRampLogger() { }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        // Dynamic registration must explicitly honor the class annotation.
        if (AngularRampLogger.class.isAnnotationPresent(Disabled.class)) return;

        com.acmerobotics.roadrunner.ftc.AngularRampLogger.POWER_PER_SEC =
                0.05;

        com.acmerobotics.roadrunner.ftc.AngularRampLogger.POWER_MAX =
                0.35;

        manager.register(
                meta("Robot - Angular Ramp Logger"),
                new com.acmerobotics.roadrunner.ftc.AngularRampLogger(
                        AngularRampLogger::makeDriveView)
        );

        FtcDashboard.getInstance().withConfigRoot(root ->
                root.putVariable(
                        "AngularRampLogger",
                        ReflectionConfig.createVariableFromClass(
                                com.acmerobotics.roadrunner.ftc
                                        .AngularRampLogger.class))
        );
    }

    private static OpModeMeta meta(String name) {
        return new OpModeMeta.Builder()
                .setName(name)
                .setGroup("Team")
                .setFlavor(OpModeMeta.Flavor.TELEOP)
                .build();
    }

    private static DriveView makeDriveView(HardwareMap hardwareMap) {
        MecanumDrive drive = new MecanumDrive(
                hardwareMap, new Pose2d(0, 0, 0), false);

        if (!(drive.localizer instanceof MecanumDrive.DriveLocalizer)) {
            throw new IllegalStateException(
                    "Select DriveLocalizer in MecanumDrive. "
                            + "This test uses the four drive encoders.");
        }

        MecanumDrive.DriveLocalizer localizer =
                (MecanumDrive.DriveLocalizer) drive.localizer;

        EncoderGroup group = new LynxQuadratureEncoderGroup(
                hardwareMap.getAll(LynxModule.class),
                Arrays.asList(
                        localizer.leftFront,
                        localizer.leftBack,
                        localizer.rightFront,
                        localizer.rightBack)
        );

        return new DriveView(
                DriveType.MECANUM,
                MecanumDrive.PARAMS.inPerTick,
                MecanumDrive.PARAMS.maxWheelVel,
                MecanumDrive.PARAMS.minProfileAccel,
                MecanumDrive.PARAMS.maxProfileAccel,
                Collections.singletonList(group),
                Arrays.asList(drive.leftFront, drive.leftBack),
                Arrays.asList(drive.rightFront, drive.rightBack),
                Arrays.asList(
                        new EncoderRef(0, 0),
                        new EncoderRef(0, 1)),
                Arrays.asList(
                        new EncoderRef(0, 2),
                        new EncoderRef(0, 3)),
                Collections.emptyList(),
                Collections.emptyList(),
                drive.lazyImu,
                drive.voltageSensor,
                () -> new MotorFeedforward(
                        MecanumDrive.PARAMS.kS,
                        MecanumDrive.PARAMS.kV
                                / MecanumDrive.PARAMS.inPerTick,
                        MecanumDrive.PARAMS.kA
                                / MecanumDrive.PARAMS.inPerTick),
                0
        );
    }
}
