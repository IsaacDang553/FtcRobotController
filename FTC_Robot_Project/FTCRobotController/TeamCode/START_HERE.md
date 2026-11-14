# Organized TeamCode

This is the complete merged TeamCode module. It contains 36 Java source files,
including the prepared diagnostics, autonomous prototypes and strafe test V6.

## Install this replacement

This module is already installed in the complete FTC_Robot_Project.zip bundle.
Follow ../START_HERE.md to open that full project in Android Studio, sync Gradle,
and deploy TeamCode. No separate TeamCode folder merge is required.

## Driver Station menu for now

| Menu | Group | OpMode |
| --- | --- | --- |
| TeleOp | Drive | Mecanum TeleOp |
| TeleOp | Preparation | Robot - Hardware Inventory |
| TeleOp | Preparation | Robot - Drive Commissioning |
| TeleOp | Team | Robot - IMU Check |
| TeleOp | Team | Robot - Motor Check |
| Autonomous | Team | Robot - Forward IMU Test V2 |
| Autonomous | Team | Robot - Strafe IMU Test V6 |

These are the seven enabled OpModes from this Java module. Blocks programs and
OpModes supplied by other modules can still appear separately.

The Java Mecanum TeleOp is preserved from the upload. It has not yet been
compared with the generated Java from the Blocks TeleOp that strafes correctly.
Use Hardware Inventory and Drive Commissioning for that comparison first.

## Where the files belong

All Java paths below start at src/main/java/org/firstinspires/ftc/teamcode/.

| Folder | Contents |
| --- | --- |
| teleop/ | MecanumTeleOp |
| diagnostics/ | Hardware inventory, drive commissioning, motor/IMU checks, intake/color tests, pod test |
| tuning/ | Powered forward/strafe measurements and later Road Runner tuning |
| autonomous/ | AllianceParkingAuto, CollectAndStageAuto, YellowBallAuto |
| messages/ | Road Runner logging data classes |
| Main package | MecanumDrive, Localizer, Drawing and the alternate drive/localizer support classes |
| docs/ | Program list, calibration instructions and merge/verification details |
| reference/ | Distinct older variants outside the compiled source tree |

Package declarations now match the folders. The support classes in the main
package are required by the tuning and autonomous code; they are not menu items.

## Show a hidden program later

Later-stage programs have the import and annotation below:

```java
import com.qualcomm.robotcore.eventloop.opmode.Disabled;

@Disabled
@TeleOp(name = "Robot - Ball Color Calibration", group = "Preparation")
public class BallColorCalibration extends LinearOpMode {
    // ...
}
```

Delete or comment out only the @Disabled line in the desired file, then rebuild
and upload. Keep its @TeleOp or @Autonomous annotation. Adding @Disabled again
hides it. Disabled files still compile, so their dependencies remain necessary.

AngularRampLogger and ManualFeedforwardTuner register their menu entries in
code. Their registration methods now check the same @Disabled annotation.
Removing that annotation enables the individual tuner after rebuilding.

TuningOpModes is an optional full quickstart suite. Leave it disabled while
using the individual tuning files. LocalizationTest, ManualFeedbackTuner and
SplineTest now each have their own @TeleOp annotation and are not also
registered by that suite.

## Current robot settings

Motor directions, hardware names, IMU orientation and all MecanumDrive
calibration values are preserved from the uploaded module.

| Device | Reported connection | Direction in the current code |
| --- | --- | --- |
| frontLeft | Control Hub motor/encoder 0 | REVERSE |
| backLeft | Control Hub motor/encoder 1 | FORWARD |
| frontRight | Expansion Hub motor/encoder 3 | FORWARD |
| backRight | Expansion Hub motor/encoder 2 | FORWARD |
| imu | Control Hub internal BHI260AP | Logo RIGHT, USB DOWN |

Front means the open forks. The selected Road Runner localizer uses the four
drive encoders and IMU. It does not assume that the separate pods are installed.
The launcher motors' exact configured names and the loader hardware still need
confirmation before mechanism integration.

MecanumDrive still has placeholder scales (inPerTick and lateralInPerTick = 1),
trackWidthTicks = 0, and zero feedforward/controller gains. The timed forward
and strafe measurements can run without those scales. Road Runner trajectories
need the remaining tuning first. The autonomous files remain disabled, with
their preview/sensor-only defaults and hardware verification gates preserved.

## Next practice

1. Use Hardware Inventory to confirm names, hubs and ports.
2. Compare Drive Commissioning with the working Blocks TeleOp's Java view.
   During INIT choose the mode and power. After START, release the face buttons,
   then hold RIGHT BUMPER plus the indicated button. A movement burst lasts at
   most two seconds; release to stop or repeat. Wheel-only tests run while held.
3. Once left/right strafing is correct, use the forward and strafe IMU tests.
   START first performs small turn probes. Mark the measurement point after
   the probes, when the test is waiting for a button. Forward uses A for a
   three-second run; strafe uses A for left or B for right, up to eight seconds.
4. Record floor distance from the same fixed frame point, all encoder deltas,
   and final/maximum yaw. Use docs/ROBOT_NEXT_STEPS.md for later calibration.

See docs/PROGRAMS.md for every file's menu status and docs/VERIFICATION.md for
the checks performed. Physical strafe and autonomous route testing remain.
