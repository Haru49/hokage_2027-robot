package org.firstinspires.ftc.teamcode.biobuzz27.geometry;

/**
 * Converts horizontal points and poses using the robot's pose in the field.
 * Field origin: center of the floor. +X is spectator right and +Y is away from spectators.
 * Robot origin: floor projection of the center of the four drive wheels. +X is forward
 * and +Y is left. At zero heading these axes point along the field's +X and +Y.
 * Viewed from above, positive heading is counterclockwise. Distances are metres and headings
 * are radians, with degree conversion at the FTC-sim display/live pose boundary.
 */
public final class CoordinateTransform {
    private CoordinateTransform() {
    }

    public static Point2d robotToField(Pose2d robotPoseInField, Point2d pointInRobot) {
        double cos = Math.cos(robotPoseInField.headingRadians);
        double sin = Math.sin(robotPoseInField.headingRadians);
        return new Point2d(
                robotPoseInField.position.xMeters + (cos * pointInRobot.xMeters - sin * pointInRobot.yMeters),
                robotPoseInField.position.yMeters + (sin * pointInRobot.xMeters + cos * pointInRobot.yMeters));
    }

    public static Point2d fieldToRobot(Pose2d robotPoseInField, Point2d pointInField) {
        double cos = Math.cos(robotPoseInField.headingRadians);
        double sin = Math.sin(robotPoseInField.headingRadians);
        double deltaX = pointInField.xMeters - robotPoseInField.position.xMeters;
        double deltaY = pointInField.yMeters - robotPoseInField.position.yMeters;
        return new Point2d(cos * deltaX + sin * deltaY, -sin * deltaX + cos * deltaY);
    }

    public static Pose2d robotToField(Pose2d robotPoseInField, Pose2d poseInRobot) {
        return new Pose2d(robotToField(robotPoseInField, poseInRobot.position),
                robotPoseInField.headingRadians + poseInRobot.headingRadians);
    }

    public static Pose2d fieldToRobot(Pose2d robotPoseInField, Pose2d poseInField) {
        return new Pose2d(fieldToRobot(robotPoseInField, poseInField.position),
                poseInField.headingRadians - robotPoseInField.headingRadians);
    }

    /** Converts an FTC-sim display/live pose, whose field origin and metre axes match ours. */
    public static Pose2d fromSimFieldPose(double xMeters, double yMeters, double headingDegrees) {
        return new Pose2d(new Point2d(xMeters, yMeters), Math.toRadians(headingDegrees));
    }

    /** Use the pose's x/y in metres as-is and this equivalent heading in degrees. */
    public static double toSimFieldHeadingDegrees(Pose2d fieldPose) {
        return Math.toDegrees(fieldPose.headingRadians);
    }
}
