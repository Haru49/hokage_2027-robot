package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.Objects;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;

/** Calibrated camera geometry on a level floor. */
public final class AprilTagCorrection {
    @FunctionalInterface
    public interface GoalLayout {
        /**
         * Return a goal tag's known center only when its field pose at exposure is trusted.
         * Return null for all other IDs and whenever the goal can be in an unverified state.
         * The pose must be established independently of the pose estimator's prediction.
         */
        GoalTag trustedGoal(int id, long captureNanos);

        /**
         * A HIVE tag has two known end positions. The camera height measurement does not use the robot
         * position, so a layout may use it to choose between them, or return null when neither fits.
         */
        default GoalTag trustedGoal(int id, long captureNanos, double measuredHeightMeters) {
            return trustedGoal(id, captureNanos);
        }
    }

    public static final class GoalTag {
        public final Point2d fieldPosition;
        public final double heightMeters;

        public GoalTag(Point2d fieldPosition, double heightMeters) {
            this.fieldPosition = Objects.requireNonNull(fieldPosition, "fieldPosition");
            this.heightMeters = positive(heightMeters);
        }
    }

    private final Pose2d cameraInRobot;
    private final double cameraHeightMeters;
    private final double pitchRadians;
    private final double pitchCos;
    private final double pitchSin;
    private final GoalLayout goals;
    final long maxAgeNanos;
    final long maxPinpointGapNanos;
    private final double maxRangeMeters;
    private final double maxRmsPixels;
    private final double maxHeightErrorMeters;
    final double maxInnovationMeters;
    final double gain;

    /** Mount yaw is left-positive, pitch is up-positive, and roll is assumed zero. */
    public AprilTagCorrection(Pose2d cameraInRobot, double cameraHeightMeters, double pitchRadians,
            GoalLayout goals, long maxAgeNanos, long maxPinpointGapNanos, double maxRangeMeters,
            double maxRmsPixels, double maxHeightErrorMeters, double maxInnovationMeters, double gain) {
        if (!Double.isFinite(pitchRadians) || Math.abs(pitchRadians) > Math.PI / 2
                || maxAgeNanos <= 0 || maxPinpointGapNanos <= 0 || !(gain > 0 && gain <= 1)) {
            throw new IllegalArgumentException("Invalid pitch, time limits or correction gain");
        }
        this.cameraInRobot = Objects.requireNonNull(cameraInRobot, "cameraInRobot");
        this.cameraHeightMeters = positive(cameraHeightMeters);
        this.pitchRadians = pitchRadians;
        pitchCos = Math.cos(pitchRadians);
        pitchSin = Math.sin(pitchRadians);
        this.goals = Objects.requireNonNull(goals, "goals");
        this.maxAgeNanos = maxAgeNanos;
        this.maxPinpointGapNanos = maxPinpointGapNanos;
        this.maxRangeMeters = positive(maxRangeMeters);
        this.maxRmsPixels = positive(maxRmsPixels);
        this.maxHeightErrorMeters = positive(maxHeightErrorMeters);
        this.maxInnovationMeters = positive(maxInnovationMeters);
        this.gain = gain;
    }

    /** 正面での取付姿勢を、撮影時刻のタレット角だけ軸の周りに回す。 */
    public AprilTagCorrection atTurretAngle(Point2d axis, double angleRadians) {
        Pose2d turretAtZero = new Pose2d(axis, 0);
        Pose2d cameraInTurret = CoordinateTransform.fieldToRobot(turretAtZero, cameraInRobot);
        Pose2d atCapture = CoordinateTransform.robotToField(new Pose2d(axis, angleRadians), cameraInTurret);
        return new AprilTagCorrection(atCapture, cameraHeightMeters, pitchRadians, goals, maxAgeNanos,
                maxPinpointGapNanos, maxRangeMeters, maxRmsPixels, maxHeightErrorMeters, maxInnovationMeters, gain);
    }

    /** Lets the layout judge the HIVE tilt from this tag, also while the robot position is unknown. */
    public void judgeTilt(TagObservation tag) {
        if (validMeasurement(tag) && inRange(tag)) trustedGoal(tag);
    }

    int confirmedHiveEnd() {
        return goals instanceof HiveTagLayout ? ((HiveTagLayout) goals).confirmedEnd() : -1;
    }

    GoalTag trustedGoal(TagObservation tag) {
        return goals.trustedGoal(tag.id, tag.captureNanos, height(tag));
    }

    boolean validMeasurement(TagObservation tag) {
        return Double.isFinite(tag.rightMeters) && Double.isFinite(tag.downMeters)
                && Double.isFinite(tag.depthMeters) && tag.depthMeters > 0
                && Double.isFinite(tag.reprojectionRmsPixels) && tag.reprojectionRmsPixels >= 0;
    }

    private double height(TagObservation tag) {
        return cameraHeightMeters + pitchSin * tag.depthMeters - pitchCos * tag.downMeters;
    }

    boolean plausibleMeasurement(TagObservation tag, GoalTag goal) {
        return inRange(tag) && Math.abs(height(tag) - goal.heightMeters) <= maxHeightErrorMeters;
    }

    private boolean inRange(TagObservation tag) {
        return Math.hypot(Math.hypot(tag.rightMeters, tag.downMeters), tag.depthMeters) <= maxRangeMeters
                && tag.reprojectionRmsPixels <= maxRmsPixels;
    }

    Point2d robotPosition(TagObservation tag, GoalTag goal, double headingRadians) {
        double forward = pitchCos * tag.depthMeters + pitchSin * tag.downMeters;
        Point2d goalInRobot = CoordinateTransform.robotToField(cameraInRobot,
                new Point2d(forward, -tag.rightMeters));
        Pose2d robotAtFieldOrigin = new Pose2d(new Point2d(0, 0), headingRadians);
        Point2d fieldDisplacement = CoordinateTransform.robotToField(robotAtFieldOrigin, goalInRobot);
        return new Point2d(goal.fieldPosition.xMeters - fieldDisplacement.xMeters,
                goal.fieldPosition.yMeters - fieldDisplacement.yMeters);
    }

    private static double positive(double value) {
        if (!Double.isFinite(value) || value <= 0) {
            throw new IllegalArgumentException("Expected a finite positive value");
        }
        return value;
    }
}
