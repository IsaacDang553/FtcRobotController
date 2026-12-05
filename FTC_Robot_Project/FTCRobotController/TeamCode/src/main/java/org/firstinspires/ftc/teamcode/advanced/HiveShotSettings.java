package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.dashboard.config.Config;

/** Ballistics and RPM behavior; camera mount settings remain in HiveAimSettings. */
@Config
public final class HiveShotSettings {
    // Required measured exit-path angle. Automatic RPM stays unavailable until set.
    public static double LAUNCH_ANGLE_DEG = Double.NaN;
    public static double LAUNCHER_HEIGHT_INCHES = Double.NaN;
    // Optional lens height minus release height: when set, use camera-measured
    // target elevation instead of nominal upright CELL height minus release height.
    public static double CAMERA_UP_FROM_LAUNCHER = Double.NaN;
    public static double NOMINAL_TARGET_HEIGHT_INCHES = 60.5;
    public static boolean AUTO_RPM = true;
    public static double MIN_AUTO_RPM = 500;
    public static double MAX_AUTO_RPM = 6000;
    public static double MAX_APPROACH_DEG = 60;
    public static double OPENING_WIDTH_INCHES = 20;
    public static double BALL_DIAMETER_INCHES = 2.8; // POLLEN
    public static double OPENING_MARGIN_INCHES = 0.75;
    public static double AUTO_TRIM_LIMIT_RPM = 500;
    public static double TARGET_DEADBAND_RPM = 10;
    public static double TARGET_ROUNDING_RPM = 5;
    public static double AUTO_RPM_MATCH_TOLERANCE = 15;
    public static double LOST_TARGET_HOLD_SECONDS = 0.30;
    // Zero ramp requests full selected velocity immediately. Actual RPM still
    // has to settle inside the existing measured readiness band before a shot.
    public static double HIVE_RAMP_RPM_PER_SECOND = 0;
    public static boolean HIVE_RECOVERY_ASSIST = true;

    private HiveShotSettings() { }
}
