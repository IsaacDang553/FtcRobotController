package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.dashboard.config.Config;

/** Set before INIT. Distances are inches; angles are degrees. */
@Config
public final class HiveAimSettings {
    public static boolean BLUE_ALLIANCE = true; // INIT: D-pad left = blue, right = red
    public static String WEBCAM = AdvancedSettings.WEBCAM;
    public static int CAMERA_WIDTH = 640;
    public static int CAMERA_HEIGHT = 480;

    // Existing robot axes: +forward is the fork end, +left is the robot's left.
    // Yaw: 0 = fork end, +90 = left, 180 = rear launcher. Pitch is positive up.
    // Keep the camera level side-to-side for the CELL roll test below.
    public static double CAMERA_FORWARD = AdvancedSettings.CAMERA_FORWARD;
    public static double CAMERA_LEFT = AdvancedSettings.CAMERA_LEFT;
    public static double CAMERA_YAW = AdvancedSettings.LAUNCHER_YAW; // Confirmed: camera faces the launcher direction.
    public static double CAMERA_PITCH = AdvancedSettings.CAMERA_PITCH;
    public static double LAUNCHER_FORWARD = AdvancedSettings.LAUNCHER_FORWARD;
    public static double LAUNCHER_LEFT = AdvancedSettings.LAUNCHER_LEFT;
    public static double LAUNCHER_YAW = AdvancedSettings.LAUNCHER_YAW;
    public static boolean MOUNT_CONFIRMED = false; // Set true after measuring/checking the values above.

    public static double START_RPM = AdvancedSettings.SHOT_RPM; // currently 2250
    public static double RPM_STEP = 25;
    public static double RANGE_TOLERANCE = 1.5;
    public static double MAX_REFERENCE_TRIM_DEG = 12;
    public static boolean ENABLE_FEEDER = false; // Existing AdvancedSettings servo setup is also required.

    public static double DRIVE_POWER = 0.45;
    public static double SLOW_POWER = 0.22;
    public static double MAX_AIM_POWER = 0.22;
    public static double MIN_AIM_POWER = 0.13;
    public static double AIM_KP = 1.1;       // power/radian
    public static double AIM_KD = 0.12;      // power/(radian/second)
    public static double AIM_TOLERANCE_DEG = 1.5;
    public static double AIM_SETTLE_SECONDS = 0.25;
    public static double MAX_SHOT_SPEED = 0.75; // measured inches/second
    public static double MAX_SHOT_TURN_DEG = 5;

    // Two visible members out of four by default. A single tag can detect the
    // cluster in the SDK, but is not enough to authorize this preliminary shot.
    public static int MIN_CLUSTER_PERCENT = 50;
    public static double MAX_CELL_ROLL_DEG = 75; // Conservative subset of FIRST's abs(roll) < 90 test.
    public static double MAX_FRAME_AGE_SECONDS = 0.20;
    public static double TARGET_SETTLE_SECONDS = 0.25;
    public static double TARGET_STABILITY_INCHES = 1.5;
    public static double TARGET_STABILITY_ROLL_DEG = 6;
    public static double MIN_RANGE = 12;
    public static double MAX_RANGE = 120;

    private HiveAimSettings() { }
}
