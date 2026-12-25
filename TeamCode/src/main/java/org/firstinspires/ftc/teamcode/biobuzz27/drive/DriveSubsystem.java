package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import java.util.Objects;
import java.util.function.Consumer;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;

/** Sole owner of the four wheel targets. Physical I/O and the fixture map are supplied by the caller. */
public final class DriveSubsystem extends SubsystemBase {
    @FunctionalInterface
    public interface CollisionPredictor {
        /** Return a fixture description when the oriented chassis sweep may intersect it, or null. */
        String obstruction(Pose2d start, WheelSpeeds targets, double lookaheadSeconds);
    }

    /** Wheel tread linear speeds in m/s, positive in each wheel's forward rolling direction. */
    public static final class WheelSpeeds {
        public final double frontLeft, frontRight, rearLeft, rearRight;

        private WheelSpeeds(double frontLeft, double frontRight, double rearLeft, double rearRight) {
            this.frontLeft = frontLeft;
            this.frontRight = frontRight;
            this.rearLeft = rearLeft;
            this.rearRight = rearRight;
        }
    }

    private static final WheelSpeeds STOP = new WheelSpeeds(0, 0, 0, 0);
    private final double turnLeverMeters, maxWheelMetersPerSecond, lookaheadSeconds;
    private final long maxPoseAgeNanos;
    private final Supplier<Pose2d> pose;
    private final Supplier<Long> lastPinpointTime;
    private final LongSupplier clock;
    private final CollisionPredictor predictor;
    private final Consumer<WheelSpeeds> output;

    /** Pose and timestamp suppliers are usually bound to a PoseEstimator. */
    public DriveSubsystem(RobotModel model, double maxWheelMetersPerSecond, double lookaheadSeconds,
                          long maxPoseAgeNanos, Supplier<Pose2d> pose, Supplier<Long> lastPinpointTime,
                          LongSupplier clock, CollisionPredictor predictor, Consumer<WheelSpeeds> output) {
        if (!Double.isFinite(maxWheelMetersPerSecond) || maxWheelMetersPerSecond <= 0
                || !Double.isFinite(lookaheadSeconds) || lookaheadSeconds <= 0 || maxPoseAgeNanos <= 0) {
            throw new IllegalArgumentException("Invalid drive limits");
        }
        turnLeverMeters = .5 * model.wheelbaseMeters + .5 * model.trackWidthMeters;
        this.maxWheelMetersPerSecond = maxWheelMetersPerSecond;
        this.lookaheadSeconds = lookaheadSeconds;
        this.maxPoseAgeNanos = maxPoseAgeNanos;
        this.pose = Objects.requireNonNull(pose);
        this.lastPinpointTime = Objects.requireNonNull(lastPinpointTime);
        this.clock = Objects.requireNonNull(clock);
        this.predictor = Objects.requireNonNull(predictor);
        this.output = Objects.requireNonNull(output);
    }

    /**
     * +X spectator right, +Y away from spectators, positive yaw counterclockwise.
     * Returns a status or the fixture that blocked the request. Rechecks every movement request.
     */
    public String driveField(double xMetersPerSecond, double yMetersPerSecond, double radiansPerSecond) {
        return drive(xMetersPerSecond, yMetersPerSecond, radiansPerSecond, true, true);
    }

    /** Explicit operator path. With no field basis, positive right/away inputs mean right/forward. */
    public String driveManual(double right, double away, double turn, boolean fieldBasis, boolean predictContact) {
        return drive(right, away, turn, fieldBasis, predictContact);
    }

    private String drive(double xMetersPerSecond, double yMetersPerSecond, double radiansPerSecond,
                         boolean fieldBasis, boolean predictContact) {
        if (!Double.isFinite(Math.hypot(xMetersPerSecond, yMetersPerSecond))
                || !Double.isFinite(radiansPerSecond)) {
            stop();
            return "INVALID_INPUT";
        }
        if (xMetersPerSecond == 0 && yMetersPerSecond == 0 && radiansPerSecond == 0) {
            stop();
            return "IDLE";
        }
        Pose2d start = null;
        double forward = yMetersPerSecond;
        double left = -xMetersPerSecond;
        if (fieldBasis) {
            Long sampleTime = lastPinpointTime.get();
            long now = clock.getAsLong();
            if (sampleTime == null || now - sampleTime < 0 || now - sampleTime > maxPoseAgeNanos) {
                stop();
                return "NO_FRESH_POSE";
            }
            start = pose.get();
            if (start == null) {
                stop();
                return "NO_FRESH_POSE";
            }
            Pose2d orientation = new Pose2d(new Point2d(0, 0), start.headingRadians);
            Point2d body = CoordinateTransform.fieldToRobot(orientation,
                    new Point2d(xMetersPerSecond, yMetersPerSecond));
            forward = body.xMeters;
            left = body.yMeters;
        }
        double turn = turnLeverMeters * radiansPerSecond;
        double fl = forward - left - turn, fr = forward + left + turn;
        double rl = forward + left - turn, rr = forward - left + turn;
        double peak = Math.max(Math.max(Math.abs(fl), Math.abs(fr)), Math.max(Math.abs(rl), Math.abs(rr)));
        if (!Double.isFinite(peak)) {
            stop();
            return "INVALID_INPUT";
        }
        double scale = peak > maxWheelMetersPerSecond ? maxWheelMetersPerSecond / peak : 1;
        WheelSpeeds targets = new WheelSpeeds(fl * scale, fr * scale, rl * scale, rr * scale);
        if (fieldBasis && predictContact) {
            String obstruction;
            try {
                obstruction = predictor.obstruction(start, targets, lookaheadSeconds);
            } catch (RuntimeException failure) {
                stop();
                throw failure;
            }
            if (obstruction != null) {
                stop();
                return obstruction;
            }
        }
        output.accept(targets);
        return fieldBasis ? "DRIVING" : "ROBOT_DRIVING";
    }

    public void stop() {
        output.accept(STOP);
    }
}
