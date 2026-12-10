package org.firstinspires.ftc.teamcode.advanced;

import com.acmerobotics.dashboard.config.Config;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

/** Change these in Android Studio or FTC Dashboard before initializing an OpMode. */
@Config
public final class AdvancedSettings {
    public static double PATH_WHEEL_POWER = 0.42;
    public static double PATH_SPEED = 12.0;        // inches/second
    public static double PATH_ACCEL = 16.0;        // inches/second squared
    public static double CORNER_ACCEL = 14.0;      // inches/second squared
    public static double PATH_TURN_SPEED = 55.0;   // degrees/second
    public static double POSITION_TOLERANCE = 0.65;
    public static double HEADING_TOLERANCE = 2.0;  // degrees

    public static String WEBCAM = "Webcam 1";
    public static int TAG_ID = 583;
    public static double TAG_SIZE_INCHES = 0.0;    // 0 uses the SDK tag library size
    public static String TAG_CLUSTER = "";        // e.g. RED SCORING or BLUE SCORING
    public static double CAMERA_FORWARD = 0.0;
    public static double CAMERA_LEFT = 0.0;
    public static double CAMERA_YAW = 180.0;       // 0 = fork end, 180 = rear launcher
    public static double CAMERA_PITCH = 0.0;       // positive when the lens points up
    public static double LAUNCHER_FORWARD = 0.0;
    public static double LAUNCHER_LEFT = 0.0;
    public static double LAUNCHER_YAW = 180.0;
    public static double MAX_AIM_POWER = 0.28;

    // All X/Y coordinates below use the taped OpMode start axes.
    // For direct tracking, add this offset to the observed tag's center.
    public static double GOAL_FROM_TAG_X = 0.0;
    public static double GOAL_FROM_TAG_Y = 0.0;
    // A forward-facing camera can track a known reference tag while aiming at another point.
    public static boolean USE_MAPPED_GOAL = false;
    public static double REFERENCE_TAG_X = 0.0;
    public static double REFERENCE_TAG_Y = 0.0;
    public static double MAPPED_GOAL_X = 0.0;
    public static double MAPPED_GOAL_Y = 0.0;

    public static String FLYWHEEL_MOTOR = "launch1";
    public static DcMotorSimple.Direction FLYWHEEL_DIRECTION = DcMotorSimple.Direction.REVERSE;
    public static double WHEEL_TICKS_PER_REV = 28.0;
    public static double MAX_WHEEL_RPM = 6000.0;
    public static double SHOT_RPM = 2250.0;
    public static double FAR_SHOT_RPM = 600.0;
    public static double RPM_TOLERANCE = 50.0;
    public static double RPM_SETTLE_SECONDS = 0.22;
    public static boolean BLOCKS_FLYWHEEL_AUTO_TRIM = true;
    public static double BLOCKS_RPM_SETTLE_SECONDS = 0.08;
    public static boolean BLOCKS_FLYWHEEL_SPINUP_ASSIST = true;
    public static boolean BLOCKS_FLYWHEEL_FAST_RESPONSE = true;
    public static double TRANSFER_PREDICTION_SECONDS = 0.12;
    public static double TRANSFER_MAX_DIP_SECONDS = 0.12;
    public static double TRANSFER_DIP_TOLERANCES = 3.0;
    // Relative to the measured supply at the beginning of each RPM hold. Heuristics, not
    // battery safety thresholds or a hard current limiter. Only moderate extra assist/learning.
    public static boolean FLYWHEEL_SAG_BACKOFF = true;
    public static double FLYWHEEL_SAG_START_VOLTS = 0.75;
    public static double FLYWHEEL_SAG_FULL_VOLTS = 1.50;
    public static double FLYWHEEL_RAMP_RPM_PER_SECOND = 1000.0; // 0 applies the setpoint immediately
    public static double FLYWHEEL_CURRENT_LIMIT_AMPS = 0.0; // 0 enables telemetry alone
    public static double FLYWHEEL_CURRENT_LIMIT_SECONDS = 0.35;
    public static boolean USE_CUSTOM_FLYWHEEL_PIDF = true;
    public static double FLYWHEEL_PID_P = 10.0;
    public static double FLYWHEEL_PID_I = 0.0;
    public static double FLYWHEEL_PID_D = 0.0;
    public static double FLYWHEEL_PID_F = 13.0;
    public static boolean FLYWHEEL_RECOVERY_ASSIST = false;
    public static double FLYWHEEL_RECOVERY_EXTRA_RPM = 100.0;
    public static double FLYWHEEL_RECOVERY_SECONDS = 0.12;
    public static double RPM_TEST_STEP = 25.0;
    public static double RPM_TEST_DISTANCE_INCHES = 48.0;
    // The transfer can be commissioned independently as a servo pusher.
    public static String FEEDER_SERVO = "";
    public static double FEEDER_REST_POSITION = -1.0;
    public static double FEEDER_PUSH_POSITION = -1.0;
    public static double FEEDER_PUSH_SECONDS = 0.18;
    public static double FEEDER_REST_SECONDS = 0.22;
    public static String STAGED_BALL_SENSOR = "";  // optional DistanceSensor at the feeder
    public static double STAGED_BALL_DISTANCE = 1.5;

    public static double SCORE_X = 24.0;
    public static double SCORE_Y = 0.0;
    public static double SCORE_HEADING = 0.0;
    public static double PARK_X = 24.0;
    public static double PARK_Y = -18.0;
    public static double PARK_HEADING = 0.0;
    public static boolean ENABLE_AUTO_FEED = false;

    private AdvancedSettings() {
    }
}
