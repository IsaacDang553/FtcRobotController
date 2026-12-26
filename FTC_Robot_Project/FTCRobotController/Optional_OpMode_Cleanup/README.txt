OPTIONAL CLEANUP — install after V6.8 and only if these files exist in your project.
Back up each file first. The source is from your original TeamCode archive (and V6.3 for DrivetrainCharacterization). If you have changed any of these files since then, do not replace it; add @com.qualcomm.robotcore.eventloop.opmode.Disabled directly above its @TeleOp or @Autonomous annotation instead.
No deletions or changes to method bodies. To restore an OpMode, remove the added annotation and rebuild.
Hidden:
ForwardCheckV3.java
diagnostics/OdometryDriveTest.java
autonomous/OdometryDistanceAuto.java
LauncherMotorEncoderTest.java
DrivetrainCharacterization.java
Retained: V5 Hub yaw 12 in (known-good fallback), Pinpoint Setup, Mecanum TeleOp, Advanced Flywheel RPM Test, all competition/advanced/parking routines, all custom Blocks. User-created Blocks OpModes are not affected.
