package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.acmerobotics.roadrunner.Twist2d;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.robotcore.external.navigation.UnnormalizedAngleUnit;

/** Pinpoint V2 and two four-bar pods; +X forward, +Y left, +heading counterclockwise. */
@Config
public final class PinpointLocalizer implements Localizer {
    public static final class Params {
        public String deviceName = "pinpoint";
        // Starting offsets converted from the previously tested two-pod localizer.
        // Verify physical measurements and hand-push/rotation tests before powered routes.
        public double xPodLeftMm = -3.048;
        public double yPodForwardMm = -87.122;
        public boolean reverseX = false;
        public boolean reverseY = true;
    }
    public static Params PARAMS = new Params();
    public final GoBildaPinpointDriver driver;
    public final double appliedXOffsetMm, appliedYOffsetMm;
    public final GoBildaPinpointDriver.EncoderDirection initialParDirection, initialPerpDirection;
    private final Device device;
    private final int firmware;
    private Pose2d worldFromPinpoint, rawPose;

    /** Hardware boundary for deterministic pose/fault tests. Units: inches and radians. */
    interface Device {
        int version();
        void configure(double xMm, double yMm, GoBildaPinpointDriver.EncoderDirection x,
                       GoBildaPinpointDriver.EncoderDirection y);
        void refresh();
        GoBildaPinpointDriver.DeviceStatus status();
        Reading read();
        void resetAndCalibrate();
    }
    static final class Reading {
        final double x, y, h, vx, vy, omega;
        Reading(double x, double y, double h, double vx, double vy, double omega) {
            this.x=x; this.y=y; this.h=h; this.vx=vx; this.vy=vy; this.omega=omega;
        }
        void validate() {
            if (!Double.isFinite(x) || !Double.isFinite(y) || !Double.isFinite(h)
                    || !Double.isFinite(vx) || !Double.isFinite(vy) || !Double.isFinite(omega))
                throw new IllegalStateException("Pinpoint returned invalid position or velocity");
        }
    }
    private static final class HubDevice implements Device {
        final GoBildaPinpointDriver driver;
        HubDevice(GoBildaPinpointDriver driver) { this.driver=driver; }
        @Override public int version() { return driver.getDeviceVersion(); }
        @Override public void configure(double xMm, double yMm,
                GoBildaPinpointDriver.EncoderDirection x, GoBildaPinpointDriver.EncoderDirection y) {
            driver.setErrorDetectionType(GoBildaPinpointDriver.ErrorDetectionType.CRC);
            // Explicit scope also restores the expected packet after another OpMode changed it.
            driver.setBulkReadScope(GoBildaPinpointDriver.Register.DEVICE_STATUS,
                    GoBildaPinpointDriver.Register.LOOP_TIME,
                    GoBildaPinpointDriver.Register.X_ENCODER_VALUE, GoBildaPinpointDriver.Register.Y_ENCODER_VALUE,
                    GoBildaPinpointDriver.Register.X_POSITION, GoBildaPinpointDriver.Register.Y_POSITION,
                    GoBildaPinpointDriver.Register.H_ORIENTATION,
                    GoBildaPinpointDriver.Register.X_VELOCITY, GoBildaPinpointDriver.Register.Y_VELOCITY,
                    GoBildaPinpointDriver.Register.H_VELOCITY);
            driver.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
            driver.setOffsets(xMm, yMm, DistanceUnit.MM);
            driver.setEncoderDirections(x, y);
        }
        @Override public void refresh() { driver.update(); }
        @Override public GoBildaPinpointDriver.DeviceStatus status() { return driver.getDeviceStatus(); }
        @Override public Reading read() {
            return new Reading(driver.getPosX(DistanceUnit.INCH), driver.getPosY(DistanceUnit.INCH),
                    driver.getHeading(UnnormalizedAngleUnit.RADIANS), driver.getVelX(DistanceUnit.INCH),
                    driver.getVelY(DistanceUnit.INCH), driver.getHeadingVelocity(UnnormalizedAngleUnit.RADIANS));
        }
        @Override public void resetAndCalibrate() { driver.resetPosAndIMU(); }
    }
    public PinpointLocalizer(HardwareMap map, Pose2d initialPose) {
        this(map.get(GoBildaPinpointDriver.class, deviceName()), initialPose);
    }
    private PinpointLocalizer(GoBildaPinpointDriver driver, Pose2d pose) {
        this(driver, new HubDevice(driver), pose, PARAMS);
    }
    /** Compatibility constructor. Four-bar encoder scale is independent of drive-wheel scale. */
    public PinpointLocalizer(HardwareMap map, double ignoredDriveInPerTick, Pose2d pose) {
        this(map, pose);
    }
    PinpointLocalizer(Device device, Pose2d pose, Params params) { this(null, device, pose, params); }
    private PinpointLocalizer(GoBildaPinpointDriver driver, Device device, Pose2d pose, Params params) {
        validatePose(pose);
        if (!Double.isFinite(params.xPodLeftMm) || !Double.isFinite(params.yPodForwardMm))
            throw new IllegalArgumentException("Pinpoint pod offsets must be finite millimeters");
        this.driver=driver; this.device=device;
        appliedXOffsetMm=params.xPodLeftMm; appliedYOffsetMm=params.yPodForwardMm;
        initialParDirection=direction(params.reverseX); initialPerpDirection=direction(params.reverseY);
        firmware=device.version();
        // Firmware 1/2 belong to the original board; V2 firmware starts at 3.
        if (firmware<3) throw new IllegalStateException(
                "Expected Pinpoint V2 firmware (3 or newer); read " + firmware + ". Check device and I2C cable.");
        device.configure(appliedXOffsetMm, appliedYOffsetMm, initialParDirection, initialPerpDirection);
        awaitReady(0);
        adoptReading(device.read());
        setPose(pose);
        // No reset/calibration here: consecutive Blocks construct drives repeatedly.
        // Rebase the coordinate frame without restarting the IMU between movements.
    }
    private static String deviceName() {
        if (PARAMS.deviceName==null || PARAMS.deviceName.trim().isEmpty())
            throw new IllegalArgumentException("Set the Pinpoint configuration name");
        return PARAMS.deviceName.trim();
    }
    private static GoBildaPinpointDriver.EncoderDirection direction(boolean reverse) {
        return reverse ? GoBildaPinpointDriver.EncoderDirection.REVERSED
                : GoBildaPinpointDriver.EncoderDirection.FORWARD;
    }
    private void awaitReady(double minimumSeconds) {
        long started=System.nanoTime();
        while (true) {
            if (Thread.currentThread().isInterrupted())
                throw new IllegalStateException("Pinpoint initialization interrupted");
            device.refresh();
            GoBildaPinpointDriver.DeviceStatus status=device.status();
            double elapsed=(System.nanoTime()-started)*1e-9;
            if (status==GoBildaPinpointDriver.DeviceStatus.READY && elapsed>=minimumSeconds) return;
            if (status!=GoBildaPinpointDriver.DeviceStatus.READY
                    && status!=GoBildaPinpointDriver.DeviceStatus.CALIBRATING
                    && status!=GoBildaPinpointDriver.DeviceStatus.NOT_READY)
                throw new IllegalStateException("Pinpoint: " + status + ". Check both pods and the I2C connection.");
            if (elapsed>2) throw new IllegalStateException("Pinpoint did not become READY within 2 seconds");
            try { Thread.sleep(10); }
            catch (InterruptedException stopped) {
                Thread.currentThread().interrupt();
                throw new IllegalStateException("Pinpoint initialization interrupted", stopped);
            }
        }
    }
    /** Explicit stationary calibration for setup/initialization; never call while driving. */
    public void resetAndCalibrate(Pose2d pose) {
        validatePose(pose);
        device.resetAndCalibrate();
        awaitReady(.30);
        adoptReading(device.read());
        setPose(pose);
    }
    public int firmwareVersion() { return firmware; }
    public String deviceStatus() { return String.valueOf(device.status()); }
    private static void validatePose(Pose2d pose) {
        if (pose==null || !Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(pose.heading.log()))
            throw new IllegalArgumentException("Pose must contain finite coordinates and heading");
    }
    private void adoptReading(Reading reading) {
        reading.validate();
        rawPose=new Pose2d(reading.x, reading.y, reading.h);
    }
    // Optional mode for a vertical Pinpoint. Only raw counts come from the board.
    private IMU hub;
    private Pose2d hubPose;
    private double previousYaw;
    private int previousX, previousY;
    private long previousTime;

    void useHubYaw(IMU imu, Pose2d origin) {
        hub = imu;
        refreshReady();
        baseline(origin);
    }

    private void baseline(Pose2d origin) {
        hubPose = origin;
        previousX = driver.getEncoderX();
        previousY = driver.getEncoderY();
        previousYaw = yaw();
        previousTime = System.nanoTime();
    }

    private double yaw() {
        double value = hub.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        if (!Double.isFinite(value)) throw new IllegalStateException("Invalid Control Hub yaw");
        return value;
    }

    private PoseVelocity2d updateFromHub() {
        int x = driver.getEncoderX();
        int y = driver.getEncoderY();
        double heading = yaw();
        long now = System.nanoTime();
        double seconds = (now - previousTime) * 1e-9;
        double turn = Math.IEEEremainder(heading - previousYaw, 2 * Math.PI);
        // Raw counts ignore Pinpoint direction settings. Apply each sign once.
        int forward = x - previousX;
        int left = y - previousY;
        if (initialParDirection == GoBildaPinpointDriver.EncoderDirection.REVERSED) forward = -forward;
        if (initialPerpDirection == GoBildaPinpointDriver.EncoderDirection.REVERSED) left = -left;
        Vector2d delta = centerMotion(forward, left, turn, appliedXOffsetMm, appliedYOffsetMm);
        hubPose = hubPose.plus(new Twist2d(delta, turn));
        previousX = x;
        previousY = y;
        previousYaw = heading;
        previousTime = now;
        double rate = seconds > 0 ? 1 / seconds : 0;
        return new PoseVelocity2d(delta.times(rate), turn * rate);
    }

    static Vector2d centerMotion(int forward, int left, double turn, double xLeft, double yForward) {
        // Same rigid-body offset correction as TwoPodLocalizer, with the SDK four-bar scale.
        double ticksPerMm = 19.894367218017578;
        return new Vector2d((forward / ticksPerMm + xLeft * turn) / 25.4,
                (left / ticksPerMm - yForward * turn) / 25.4);
    }

    @Override public void setPose(Pose2d pose) {
        if (hub != null) {
            validatePose(pose);
            baseline(pose);
            return;
        }
        validatePose(pose);
        worldFromPinpoint=pose.times(rawPose.inverse());
    }
    @Override public Pose2d getPose() { return hub == null ? worldFromPinpoint.times(rawPose) : hubPose; }
    private void refreshReady() {
        device.refresh();
        if (device.status()!=GoBildaPinpointDriver.DeviceStatus.READY)
            throw new IllegalStateException("Pinpoint: " + device.status() + ". Stop and check tracking.");
    }

    @Override public PoseVelocity2d update() {
        refreshReady();
        if (hub != null) return updateFromHub();
        Reading reading=device.read();
        adoptReading(reading);
        Vector2d robotVelocity=Rotation2d.fromDouble(-rawPose.heading.log())
                .times(new Vector2d(reading.vx, reading.vy));
        return new PoseVelocity2d(robotVelocity, reading.omega);
    }
}
