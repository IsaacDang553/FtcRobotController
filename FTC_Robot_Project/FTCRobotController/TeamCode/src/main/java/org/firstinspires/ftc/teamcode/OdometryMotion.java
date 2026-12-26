package org.firstinspires.ftc.teamcode;

import com.acmerobotics.roadrunner.Pose2d;
import com.acmerobotics.roadrunner.PoseVelocity2d;
import com.acmerobotics.roadrunner.Rotation2d;
import com.acmerobotics.roadrunner.Vector2d;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.util.ElapsedTime;

import java.util.function.BooleanSupplier;
import java.util.function.Consumer;
import java.util.function.Function;

/** Runs short pose-feedback moves using a single, continuously updated localizer. */
public final class OdometryMotion {
    static final class DriveSetpoint {
        final Vector2d tangent;
        final double progress;
        final double remaining;
        final double offLine;
        final double headingDegrees;
        final double drivePower;
        final double turnPower;
        final double wheelPower;

        DriveSetpoint(Vector2d tangent, double progress, double remaining, double offLine,
                     double headingDegrees, double drivePower, double turnPower, double wheelPower) {
            this.tangent = tangent;
            this.progress = progress;
            this.remaining = remaining;
            this.offLine = offLine;
            this.headingDegrees = headingDegrees;
            this.drivePower = drivePower;
            this.turnPower = turnPower;
            this.wheelPower = wheelPower;
        }
    }

    public static final class Move {
        public final String label;
        public final double targetX;
        public final double targetY;
        public final double headingDegrees;
        public final double turnDegrees;

        private final double axisX;
        private final double axisY;
        private final boolean forwardDrive;
        private final double maxWheelPower;
        private final double cruisePower;

        private Move(String label, double targetX, double targetY, double headingDegrees,
                     double turnDegrees, double axisX, double axisY, boolean forwardDrive,
                     double maxWheelPower, double cruisePower) {
            if (!(maxWheelPower >= 0 && maxWheelPower <= 1)) {
                throw new IllegalArgumentException("Maximum motor power must be from 0 to 1.");
            }
            this.label = label;
            this.targetX = targetX;
            this.targetY = targetY;
            this.headingDegrees = headingDegrees;
            this.turnDegrees = turnDegrees;
            this.axisX = axisX;
            this.axisY = axisY;
            this.forwardDrive = forwardDrive;
            this.maxWheelPower = maxWheelPower;
            this.cruisePower = cruisePower;
        }

        /** Axis and destination are specified in the coordinate frame at OpMode start. */
        public static Move drive(String label, double targetX, double targetY, double headingDegrees,
                                 double axisX, double axisY, boolean forwardDrive) {
            return drive(label, targetX, targetY, headingDegrees, axisX, axisY, forwardDrive,
                    1.0, forwardDrive ? 0.25 : 0.45);
        }

        /** Limits the power of each wheel, including heading and endpoint corrections. */
        public static Move drive(String label, double targetX, double targetY, double headingDegrees,
                                 double axisX, double axisY, boolean forwardDrive, double maxWheelPower) {
            return drive(label, targetX, targetY, headingDegrees, axisX, axisY, forwardDrive,
                    maxWheelPower, maxWheelPower);
        }

        private static Move drive(String label, double targetX, double targetY, double headingDegrees,
                                  double axisX, double axisY, boolean forwardDrive, double maxWheelPower,
                                  double cruisePower) {
            double length = Math.hypot(axisX, axisY);
            if (length == 0 || !Double.isFinite(length)) {
                throw new IllegalArgumentException("A drive move needs a finite, nonzero direction.");
            }
            return new Move(label, targetX, targetY, headingDegrees, 0,
                    axisX / length, axisY / length, forwardDrive, maxWheelPower, cruisePower);
        }

        public static Move turn(String label, double degrees, double centerX, double centerY) {
            return new Move(label, centerX, centerY, Double.NaN, degrees, 0, 0, false, 1.0, 0.30);
        }

        public static Move turn(String label, double degrees, double centerX, double centerY,
                                double maxWheelPower) {
            return new Move(label, centerX, centerY, Double.NaN, degrees, 0, 0, false,
                    maxWheelPower, maxWheelPower);
        }

        /** Turns to a field heading and corrects large center drift after braking. */
        public static Move turnTo(String label, double headingDegrees, double centerX, double centerY) {
            return new Move(label, centerX, centerY, headingDegrees, 0, 0, 0, false, 1.0, 0.30);
        }

        public boolean isTurn() {
            return axisX == 0 && axisY == 0;
        }

        private boolean holdsCenter() {
            return isTurn() && !Double.isNaN(headingDegrees);
        }
    }

    public static final class Result {
        public final Move move;
        private final Pose2d start;
        private final double targetTurnDegrees;
        public Pose2d pose;
        public String status = "Moving";
        public boolean complete;
        public double turnDegrees;
        public double peakCenterTravel;
        public double peakWheelPower;
        public boolean adaptiveTranslation;
        public double approachVoltage = Double.NaN;
        public double approachSpeed;
        public double approachBoost;
        public double peakApproachBoost;
        public double approachRequested;
        public double approachApplied;
        public double approachBrakeMargin;
        public boolean calibratedBraking;
        public double calibratedSpeed;
        public double calibratedCutoff;

        private Result(Move move, Pose2d start) {
            this.move = move;
            this.start = start;
            pose = start;
            targetTurnDegrees = Double.isNaN(move.headingDegrees) ? move.turnDegrees
                    : Math.toDegrees(Rotation2d.exp(Math.toRadians(move.headingDegrees)).minus(start.heading));
        }

        public double along() {
            return (pose.position.x - start.position.x) * move.axisX
                    + (pose.position.y - start.position.y) * move.axisY;
        }

        public double offLine() {
            return move.axisX * (pose.position.y - move.targetY)
                    - move.axisY * (pose.position.x - move.targetX);
        }

        public double endpointError() {
            return Math.hypot(move.targetX - pose.position.x, move.targetY - pose.position.y);
        }

        private double remaining() {
            return (move.targetX - pose.position.x) * move.axisX
                    + (move.targetY - pose.position.y) * move.axisY;
        }

        private double headingError() {
            // turnDegrees accumulates yaw steps, so 360 degrees stays distinct from zero.
            return targetTurnDegrees - turnDegrees;
        }

        private void sample(Pose2d current) {
            validatePose(current);
            turnDegrees += Math.toDegrees(current.heading.minus(pose.heading));
            pose = current;
            peakCenterTravel = Math.max(peakCenterTravel,
                    Math.hypot(current.position.x - start.position.x, current.position.y - start.position.y));
        }

        private boolean positionWithinTolerance() {
            if (move.holdsCenter()) {
                return endpointError() <= 2.0;
            }
            return Math.abs(remaining()) <= 0.75 && Math.abs(offLine()) <= 1.5;
        }

        private boolean withinTolerance(double turnToleranceDegrees) {
            if (move.isTurn()) {
                return Math.abs(headingError()) <= turnToleranceDegrees
                        && (!move.holdsCenter() || positionWithinTolerance());
            }
            return positionWithinTolerance() && Math.abs(headingError()) <= 2.0;
        }
    }

    private static final double BLOCK_TURN_TOLERANCE_DEGREES = 0.3;
    private static final double PROGRESS_INTERVAL = 1.5;
    private static final double MAX_TRANSLATION_OFF_LINE = 4.0;
    private static final double MAX_TRANSLATION_HEADING_ERROR = 8.0;
    private static final double SETTLE_SECONDS = 0.6;
    private static final double RAMP_PER_SECOND = 0.5;
    private static final Vector2d STILL = new Vector2d(0, 0);
    private static final PoseVelocity2d STOPPED = new PoseVelocity2d(STILL, 0);

    private final LinearOpMode opMode;
    private final MecanumDrive drive;

    private final boolean blocksStartup;

    public OdometryMotion(LinearOpMode opMode, MecanumDrive drive) {
        this(opMode, drive, false);
    }

    OdometryMotion(LinearOpMode opMode, MecanumDrive drive, boolean blocksStartup) {
        this.blocksStartup = blocksStartup;
        this.opMode = opMode;
        this.drive = drive;
    }

    public Result run(Move move, BooleanSupplier cancel, Consumer<Result> show) {
        return run(move, cancel, show, null);
    }

    /** Follows setpoints along a continuous path and settles at the move's final pose. */
    Result run(Move move, BooleanSupplier cancel, Consumer<Result> show,
               Function<Pose2d, DriveSetpoint> profile) {
        Result result = new Result(move, drive.localizer.getPose());
        try {
            if (stopping(cancel)) {
                result.status = "Canceled";
                return result;
            }
            if (move.maxWheelPower == 0) {
                result.status = "Stopped - 0% motor power";
                return result;
            }
            drive.updatePoseEstimate();
            Pose2d start = drive.localizer.getPose();
            validatePose(start);
            result = new Result(move, start);
            if (!approach(result, cancel, show, profile) || !brake(result, cancel, show)) {
                return result;
            }

            double headingError = Math.abs(result.headingError());
            double trimTolerance = blocksStartup ? BLOCK_TURN_TOLERANCE_DEGREES : 1.0;
            if (move.isTurn() && headingError > trimTolerance && headingError <= 8.0) {
                if (!trimTurn(result, cancel, show, trimTolerance) || !brake(result, cancel, show)) {
                    return result;
                }
                headingError = Math.abs(result.headingError());
            }
            boolean needsPositionTrim = !result.positionWithinTolerance()
                    || !move.isTurn() && headingError > 2.0;
            // Correct small endpoint errors once, including center drift at route waypoints.
            if ((!move.isTurn() || move.holdsCenter()) && needsPositionTrim
                    && result.endpointError() <= MAX_TRANSLATION_OFF_LINE
                    && headingError < MAX_TRANSLATION_HEADING_ERROR) {
                if (!trimPosition(result, cancel, show) || !brake(result, cancel, show)) {
                    return result;
                }
            }
            result.complete = result.withinTolerance(blocksStartup ? BLOCK_TURN_TOLERANCE_DEGREES : 3.0);
            result.status = result.complete ? "Complete - within tolerance" : "Stopped - review final pose";
        } catch (IllegalStateException failure) {
            result.status = stopping(cancel) ? "Canceled" : "Aborted - " + failure.getMessage();
        } finally {
            drive.setDrivePowers(STOPPED);
        }
        return result;
    }

    static double startupRamp(double elapsed) {
        // Reach 18% in 90 ms, then resume the normal slope. The caller still
        // caps the request by distance, cruise power and individual wheel limits.
        return Math.min(2.0 * elapsed, 0.18 + RAMP_PER_SECOND * (elapsed - 0.09));
    }

    private boolean approach(Result result, BooleanSupplier cancel, Consumer<Result> show,
                             Function<Pose2d, DriveSetpoint> profile) {
        Move move = result.move;
        boolean turning = move.isTurn();
        double turnDirection = Math.signum(result.targetTurnDegrees);
        double brakeMargin = turning ? 1.8 : move.forwardDrive ? 0.4 : 0.6;
        double timeLimit = turning ? 3 + Math.abs(result.targetTurnDegrees) / 35.0 : 10.0;
        if (profile != null) {
            timeLimit = Math.max(timeLimit, 4.0 + profile.apply(result.pose).remaining / 4.0);
        }
        ElapsedTime timer = new ElapsedTime();
        double checkpointTime = 0;
        double checkpointProgress = 0;
        // Scope the experiment to individual Blocks translations (relative and field).
        // Joined paths and all turn controllers retain their established behavior.
        AdaptiveTranslation adaptive = blocksStartup && profile == null && !turning
                ? new AdaptiveTranslation() : null;
        double previousPower = 0;
        // V7: use identified braking only on individual Blocks moves within tested power range.
        boolean calibrated = blocksStartup && profile == null && move.maxWheelPower <= 0.35;
        CalibratedDynamics.SpeedWindow speedWindow = new CalibratedDynamics.SpeedWindow();
        if (adaptive != null) {
            result.adaptiveTranslation = true;
            adaptive.setVoltage(drive.voltageSensor.getVoltage());
        }
        while (sample(result, cancel)) {
            double elapsed = timer.seconds();
            DriveSetpoint setpoint = profile == null ? null : profile.apply(result.pose);
            double progress = setpoint != null ? setpoint.progress
                    : turning ? turnDirection * result.turnDegrees : result.along();
            double remaining = setpoint != null ? setpoint.remaining
                    : turning ? turnDirection * result.headingError() : result.remaining();
            double offLine = setpoint == null ? result.offLine() : setpoint.offLine;
            double headingError = setpoint == null ? result.headingError()
                    : Math.toDegrees(Rotation2d.exp(Math.toRadians(setpoint.headingDegrees)).minus(result.pose.heading));
            if (progress < (turning ? -5.0 : -1.0)) {
                result.status = "Aborted - moving in the wrong direction";
                return false;
            }
            double headingLimit = setpoint == null ? MAX_TRANSLATION_HEADING_ERROR : 45.0;
            if (!turning && (Math.abs(headingError) >= headingLimit
                    || Math.abs(offLine) > MAX_TRANSLATION_OFF_LINE)) {
                result.status = "Aborted - robot moved off course";
                return false;
            }
            if (adaptive != null) {
                if (adaptive.observe(elapsed, progress, remaining, previousPower,
                        Math.min(move.cruisePower, move.maxWheelPower))) {
                    adaptive.setVoltage(drive.voltageSensor.getVoltage());
                }
                result.approachVoltage = adaptive.voltage();
                result.approachSpeed = adaptive.velocity();
                result.approachBoost = adaptive.boost();
                result.peakApproachBoost = Math.max(result.peakApproachBoost, adaptive.boost());
                result.approachBrakeMargin = adaptive.brakeMargin(brakeMargin);
            }
            double cutoff = adaptive == null ? brakeMargin : result.approachBrakeMargin;
            if (calibrated) {
                speedWindow.update(elapsed, progress);
                // Default to legacy margin if a long control-loop delay makes speed stale.
                if (speedWindow.valid()) {
                    double h = result.pose.heading.toDouble();
                    double forward = move.axisX * Math.cos(h) + move.axisY * Math.sin(h);
                    double left = -move.axisX * Math.sin(h) + move.axisY * Math.cos(h);
                    cutoff = turning ? CalibratedDynamics.turnCutoff(speedWindow.speed(), turnDirection)
                            : CalibratedDynamics.translationCutoff(speedWindow.speed(), forward, left);
                    result.calibratedBraking = true;
                    result.calibratedSpeed = speedWindow.speed();
                    result.calibratedCutoff = cutoff;
                } else {
                    result.calibratedBraking = false;
                }
            }
            if (adaptive != null) result.approachBrakeMargin = cutoff;
            if (remaining <= cutoff) return true;
            if (elapsed >= timeLimit) {
                result.status = "Aborted - time limit";
                return false;
            }
            if (elapsed - checkpointTime >= PROGRESS_INTERVAL) {
                if (progress - checkpointProgress < (turning ? 2.0 : 0.25)) {
                    result.status = "Aborted - little progress toward target";
                    return false;
                }
                checkpointTime = elapsed;
                checkpointProgress = progress;
            }

            double ramp = blocksStartup && profile == null && move.forwardDrive && !turning
                    ? startupRamp(elapsed) : RAMP_PER_SECOND * elapsed;
            if (turning) {
                double turn = Math.min(ramp, Math.min(move.cruisePower, Math.max(0.14, 0.007 * remaining)));
                applyPower(result, new PoseVelocity2d(STILL, turnDirection * turn));
            } else {
                double correction = clip(-0.20 * offLine, 0.35);
                double axisX = setpoint == null ? move.axisX : setpoint.tangent.x;
                double axisY = setpoint == null ? move.axisY : setpoint.tangent.y;
                double fieldX = axisX - axisY * correction;
                double fieldY = axisY + axisX * correction;
                double requested = move.forwardDrive ? Math.max(blocksStartup ? 0.18 : 0.12, 0.035 * remaining)
                        : Math.max(0.24, 0.045 * remaining);
                if (adaptive != null) {
                    double heading = result.pose.heading.toDouble();
                    double cos = Math.cos(heading), sin = Math.sin(heading);
                    requested = adaptive.requested(remaining, fieldX * cos + fieldY * sin,
                            fieldY * cos - fieldX * sin, move.forwardDrive);
                    result.approachRequested = requested;
                }
                double driveLimit = setpoint == null ? move.cruisePower : setpoint.drivePower;
                double power = Math.min(ramp, Math.min(driveLimit, requested));
                if (setpoint != null) {
                    // Give the chassis time to catch up with a turn while it follows the path.
                    double headingLag = Math.max(0.0, Math.abs(headingError) - 4.0);
                    power /= 1.0 + 0.12 * headingLag;
                }
                PoseVelocity2d command = setpoint == null
                        ? translation(result, fieldX, fieldY, power)
                        : translation(result.pose.heading.toDouble(), fieldX, fieldY, power,
                                clip(0.018 * headingError, setpoint.turnPower), setpoint.wheelPower);
                if (adaptive != null) {
                    previousPower = Math.abs(command.linearVel.x) + Math.abs(command.linearVel.y);
                    result.approachApplied = previousPower;
                }
                applyPower(result, command);
            }
            show.accept(result);
            opMode.sleep(20);
        }
        return false;
    }

    private boolean brake(Result result, BooleanSupplier cancel, Consumer<Result> show) {
        drive.setDrivePowers(STOPPED);
        result.status = "Braking";
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < SETTLE_SECONDS && sample(result, cancel)) {
            show.accept(result);
            opMode.sleep(20);
        }
        return !stopping(cancel);
    }

    private boolean trimPosition(Result result, BooleanSupplier cancel, Consumer<Result> show) {
        double initialError = result.endpointError();
        result.status = "Correcting endpoint";
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < 1.2 && sample(result, cancel)) {
            double error = result.endpointError();
            if (error <= 0.60 && Math.abs(result.headingError()) <= 2.0) {
                break;
            }
            if (error > initialError + 0.5 || error > MAX_TRANSLATION_OFF_LINE
                    || Math.abs(result.headingError()) >= MAX_TRANSLATION_HEADING_ERROR) {
                break;
            }
            PoseVelocity2d power = error > 0.60
                    ? translation(result, result.move.targetX - result.pose.position.x,
                            result.move.targetY - result.pose.position.y, Math.min(0.30, 0.20 + 0.06 * error))
                    : fineTurn(result.headingError(), result.move.maxWheelPower);
            applyPower(result, power);
            show.accept(result);
            opMode.sleep(20);
        }
        return !stopping(cancel);
    }

    private boolean trimTurn(Result result, BooleanSupplier cancel, Consumer<Result> show,
                             double toleranceDegrees) {
        double initialError = Math.abs(result.headingError());
        result.status = "Correcting angle";
        ElapsedTime timer = new ElapsedTime();
        while (timer.seconds() < 0.7 && sample(result, cancel)) {
            double error = result.headingError();
            if (Math.abs(error) <= toleranceDegrees || Math.abs(error) > initialError + 2.0) {
                break;
            }
            applyPower(result, fineTurn(error, result.move.maxWheelPower));
            show.accept(result);
            opMode.sleep(20);
        }
        return !stopping(cancel);
    }

    private static PoseVelocity2d fineTurn(double error, double maxWheelPower) {
        double power = Math.min(Math.min(0.16, maxWheelPower), 0.10 + 0.012 * Math.abs(error));
        return new PoseVelocity2d(STILL, Math.copySign(power, error));
    }

    private void applyPower(Result result, PoseVelocity2d command) {
        // The largest absolute mecanum wheel command is the sum of these magnitudes.
        double peak = Math.abs(command.linearVel.x) + Math.abs(command.linearVel.y) + Math.abs(command.angVel);
        result.peakWheelPower = Math.max(result.peakWheelPower, Math.min(1.0, peak));
        drive.setDrivePowers(command);
    }

    private static PoseVelocity2d translation(Result result, double fieldX, double fieldY, double power) {
        // Give straight moves more steering authority as heading error grows.
        double steeringCap = result.move.forwardDrive ? 0.14 : 0.06;
        double turn = clip(0.018 * result.headingError(), Math.min(steeringCap, 0.5 * power));
        return translation(result.pose.heading.toDouble(), fieldX, fieldY, power, turn, result.move.maxWheelPower);
    }

    private static PoseVelocity2d translation(double heading, double fieldX, double fieldY, double power,
                                              double turn, double wheelPower) {
        double cos = Math.cos(heading), sin = Math.sin(heading);
        double forward = fieldX * cos + fieldY * sin;
        double left = fieldY * cos - fieldX * sin;
        // The mecanum mix can add translation and turn on the same wheel.
        double limit = Math.min(1.0, wheelPower / (power + Math.abs(turn)));
        double scale = power * limit / (Math.abs(forward) + Math.abs(left));
        return new PoseVelocity2d(new Vector2d(forward * scale, left * scale), turn * limit);
    }

    private boolean sample(Result result, BooleanSupplier cancel) {
        if (stopping(cancel)) {
            result.status = "Canceled";
            return false;
        }
        drive.updatePoseEstimate();
        result.sample(drive.localizer.getPose());
        if (stopping(cancel)) {
            result.status = "Canceled";
            return false;
        }
        return true;
    }

    private boolean stopping(BooleanSupplier cancel) {
        return opMode.isStopRequested() || Thread.currentThread().isInterrupted() || cancel.getAsBoolean();
    }

    private static void validatePose(Pose2d pose) {
        if (!Double.isFinite(pose.position.x) || !Double.isFinite(pose.position.y)
                || !Double.isFinite(pose.heading.toDouble())) {
            throw new IllegalStateException("Odometry pose is unavailable.");
        }
    }

    private static double clip(double value, double magnitude) {
        return Math.max(-magnitude, Math.min(magnitude, value));
    }
}
