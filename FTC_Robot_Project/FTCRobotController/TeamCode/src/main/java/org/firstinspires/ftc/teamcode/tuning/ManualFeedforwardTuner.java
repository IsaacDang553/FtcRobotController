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

// START automatically drives forward/back along a 24-inch reference profile.
// Allow extra stopping space. Y selects joystick control; B resumes tuning.
// Finish distance calibration and angular ramp analysis first.
@Disabled // Enable after distance calibration and angular ramp analysis.
public final class ManualFeedforwardTuner {
    private ManualFeedforwardTuner() { }

    @OpModeRegistrar
    public static void register(OpModeManager manager) {
        // Dynamic registration must explicitly honor the class annotation.
        if (ManualFeedforwardTuner.class.isAnnotationPresent(Disabled.class)) return;

        com.acmerobotics.roadrunner.ftc.ManualFeedforwardTuner.DISTANCE =
                24.0;

        manager.register(
                meta("Robot - Feedforward Tuner"),
                new com.acmerobotics.roadrunner.ftc.ManualFeedforwardTuner(
                        ManualFeedforwardTuner::makeDriveView)
        );

        FtcDashboard.getInstance().withConfigRoot(root ->
                root.putVariable(
                        "ManualFeedforwardTuner",
                        ReflectionConfig.createVariableFromClass(
                                com.acmerobotics.roadrunner.ftc
                                        .ManualFeedforwardTuner.class))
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
