package org.firstinspires.ftc.teamcode.biobuzz27.geometry;

/** Entry point for geometry checks on a PC using only the JDK. */
public final class RobotGeometryPcChecks {
    private static final double TOLERANCE = 1e-12;
    private static final Pose2d FIELD_ORIGIN = pose(0.0, 0.0, 0.0);
    private static int passed;
    private static int failed;

    public static void main(String[] args) {
        run("zero heading: forward and left", RobotGeometryPcChecks::zeroHeading);
        run("translation and local origin", RobotGeometryPcChecks::translation);
        run("+90 degrees: front and left", RobotGeometryPcChecks::positiveQuarterTurn);
        run("-90 degrees: front and left", RobotGeometryPcChecks::negativeQuarterTurn);
        run("+180 and -180 degrees point back", RobotGeometryPcChecks::halfTurns);
        run("30 degrees with translation", RobotGeometryPcChecks::arbitraryAngle);
        run("pose heading adds and subtracts across the seam", RobotGeometryPcChecks::poseHeading);
        run("point round trips in both directions", RobotGeometryPcChecks::pointRoundTrips);
        run("pose round trips in both directions", RobotGeometryPcChecks::poseRoundTrips);
        run("simulated left turn and diagonal in metres and degrees", RobotGeometryPcChecks::simPose);
        run("orientation wraps at full turns and at +/-pi", RobotGeometryPcChecks::angleBoundaries);
        run("four wheel centers use the correct signs and spans", RobotGeometryPcChecks::wheelCenters);
        run("invalid wheel spans rejected", RobotGeometryPcChecks::invalidSpans);
        run("non-finite point coordinates and headings rejected", RobotGeometryPcChecks::invalidCoordinates);

        System.out.printf("%d passed, %d failed%n", passed, failed);
        if (failed != 0) {
            throw new AssertionError("Robot geometry checks failed");
        }
    }

    private static void zeroHeading() {
        assertPoint(0.4, 0.0, CoordinateTransform.robotToField(FIELD_ORIGIN, point(0.4, 0.0)));
        assertPoint(0.0, 0.2, CoordinateTransform.robotToField(FIELD_ORIGIN, point(0.0, 0.2)));
        assertPoint(0.0, -0.2, CoordinateTransform.fieldToRobot(FIELD_ORIGIN, point(0.0, -0.2)));
    }

    private static void translation() {
        Pose2d robot = pose(1.0, -0.5, 0.0);
        assertPoint(1.0, -0.5, CoordinateTransform.robotToField(robot, point(0.0, 0.0)));
        assertPoint(1.4, -0.3, CoordinateTransform.robotToField(robot, point(0.4, 0.2)));
        assertPoint(0.4, 0.2, CoordinateTransform.fieldToRobot(robot, point(1.4, -0.3)));
    }

    private static void positiveQuarterTurn() {
        Pose2d robot = pose(1.0, -0.5, Math.PI / 2);
        assertPoint(1.0, -0.1, CoordinateTransform.robotToField(robot, point(0.4, 0.0)));
        assertPoint(0.8, -0.5, CoordinateTransform.robotToField(robot, point(0.0, 0.2)));
        assertPoint(0.4, 0.2, CoordinateTransform.fieldToRobot(robot, point(0.8, -0.1)));
    }

    private static void negativeQuarterTurn() {
        Pose2d robot = pose(0.0, 0.0, -Math.PI / 2);
        assertPoint(0.0, -0.4, CoordinateTransform.robotToField(robot, point(0.4, 0.0)));
        assertPoint(0.2, 0.0, CoordinateTransform.robotToField(robot, point(0.0, 0.2)));
        assertPoint(0.4, 0.2, CoordinateTransform.fieldToRobot(robot, point(0.2, -0.4)));
    }

    private static void halfTurns() {
        for (double heading : new double[] {Math.PI, -Math.PI}) {
            Pose2d robot = pose(0.0, 0.0, heading);
            assertPoint(-0.4, -0.2, CoordinateTransform.robotToField(robot, point(0.4, 0.2)));
            assertPoint(0.4, 0.2, CoordinateTransform.fieldToRobot(robot, point(-0.4, -0.2)));
        }
    }

    private static void arbitraryAngle() {
        Pose2d robot = pose(0.5, -0.25, Math.PI / 6);
        // Equilateral triangle projections for forward 0.4 m and left 0.2 m.
        double x = 0.4 + 0.2 * Math.sqrt(3);
        double y = -0.05 + 0.1 * Math.sqrt(3);
        assertPoint(x, y, CoordinateTransform.robotToField(robot, point(0.4, 0.2)));
        assertPoint(0.4, 0.2, CoordinateTransform.fieldToRobot(robot, point(x, y)));
    }

    private static void poseHeading() {
        Pose2d robot = pose(1.0, -0.5, Math.PI / 2);
        Pose2d robotRelative = pose(0.4, 0.2, 2 * Math.PI / 3); // +120 degrees
        Pose2d fieldRelative = pose(0.8, -0.1, -5 * Math.PI / 6); // -150 degrees
        assertPose(fieldRelative, CoordinateTransform.robotToField(robot, robotRelative));
        assertPose(robotRelative, CoordinateTransform.fieldToRobot(robot, fieldRelative));
    }

    private static void pointRoundTrips() {
        Pose2d robot = pose(-0.42, 1.15, 0.731);
        Point2d local = point(-0.21, 0.37);
        Point2d field = point(1.42, -1.31);
        assertPoint(local.xMeters, local.yMeters,
                CoordinateTransform.fieldToRobot(robot, CoordinateTransform.robotToField(robot, local)));
        assertPoint(field.xMeters, field.yMeters,
                CoordinateTransform.robotToField(robot, CoordinateTransform.fieldToRobot(robot, field)));
    }

    private static void poseRoundTrips() {
        Pose2d robot = pose(-0.42, 1.15, 0.731);
        Pose2d local = pose(-0.21, 0.37, 2.71);
        Pose2d field = pose(1.42, -1.31, -2.91);
        assertPose(local, CoordinateTransform.fieldToRobot(robot, CoordinateTransform.robotToField(robot, local)));
        assertPose(field, CoordinateTransform.robotToField(robot, CoordinateTransform.fieldToRobot(robot, field)));
    }

    private static void simPose() {
        // FTC-sim TEST_REPORT.md: left turn and forward-left diagonal, measured world endpoint.
        Pose2d robot = CoordinateTransform.fromSimFieldPose(-1.38, 0.0, 60.0);
        assertPoint(-1.38, 0.0, robot.position);
        assertNear(Math.PI / 3, robot.headingRadians);
        Point2d endpoint = CoordinateTransform.robotToField(robot, point(0.3, 0.2));
        assertNear(-1.403205081, endpoint.xMeters, 1e-9);
        assertNear(0.359807621, endpoint.yMeters, 1e-9);
        assertNear(60.0, CoordinateTransform.toSimFieldHeadingDegrees(robot));
    }

    private static void angleBoundaries() {
        assertNear(0.0, pose(0.0, 0.0, 2 * Math.PI).headingRadians);
        assertNear(0.0, pose(0.0, 0.0, -2 * Math.PI).headingRadians);
        assertNear(-Math.PI, pose(0.0, 0.0, Math.PI).headingRadians);
        assertNear(-Math.PI, pose(0.0, 0.0, -Math.PI).headingRadians);
        double justBelowPi = Math.PI - 1e-6;
        assertNear(justBelowPi, pose(0.0, 0.0, justBelowPi).headingRadians);
        assertNear(-justBelowPi, pose(0.0, 0.0, Math.PI + 1e-6).headingRadians);
        assertNear(justBelowPi, pose(0.0, 0.0, -Math.PI - 1e-6).headingRadians);
        assertNear(-180.0, CoordinateTransform.toSimFieldHeadingDegrees(
                CoordinateTransform.fromSimFieldPose(0.0, 0.0, 180.0)));
    }

    private static void wheelCenters() {
        // Synthetic dimensions for this check only. They do not configure the robot.
        RobotModel robot = new RobotModel(0.40, 0.30);
        assertNear(0.40, robot.wheelbaseMeters);
        assertNear(0.30, robot.trackWidthMeters);
        assertPoint(0.20, 0.15, robot.frontLeftWheelCenter);
        assertPoint(0.20, -0.15, robot.frontRightWheelCenter);
        assertPoint(-0.20, 0.15, robot.rearLeftWheelCenter);
        assertPoint(-0.20, -0.15, robot.rearRightWheelCenter);
        assertPoint(0.85, -0.30, CoordinateTransform.robotToField(
                pose(1.0, -0.5, Math.PI / 2), robot.frontLeftWheelCenter));
    }

    private static void invalidSpans() {
        for (double invalid : new double[] {0.0, -0.4, Double.NaN, Double.POSITIVE_INFINITY}) {
            assertInvalid(() -> new RobotModel(invalid, 0.3));
            assertInvalid(() -> new RobotModel(0.4, invalid));
        }
    }

    private static void invalidCoordinates() {
        for (double invalid : new double[] {Double.NaN, Double.POSITIVE_INFINITY, Double.NEGATIVE_INFINITY}) {
            assertInvalid(() -> point(invalid, 0.0));
            assertInvalid(() -> point(0.0, invalid));
            assertInvalid(() -> pose(0.0, 0.0, invalid));
            assertInvalid(() -> CoordinateTransform.fromSimFieldPose(0.0, 0.0, invalid));
        }
    }

    private static Point2d point(double xMeters, double yMeters) {
        return new Point2d(xMeters, yMeters);
    }

    private static Pose2d pose(double xMeters, double yMeters, double headingRadians) {
        return new Pose2d(point(xMeters, yMeters), headingRadians);
    }

    private static void assertPose(Pose2d expected, Pose2d actual) {
        assertPoint(expected.position.xMeters, expected.position.yMeters, actual.position);
        assertNear(expected.headingRadians, actual.headingRadians);
    }

    private static void assertPoint(double expectedX, double expectedY, Point2d actual) {
        assertNear(expectedX, actual.xMeters);
        assertNear(expectedY, actual.yMeters);
    }

    private static void assertNear(double expected, double actual) {
        assertNear(expected, actual, TOLERANCE);
    }

    private static void assertNear(double expected, double actual, double tolerance) {
        if (!Double.isFinite(actual) || Math.abs(actual - expected) > tolerance) {
            throw new AssertionError("Expected " + expected + ", got " + actual);
        }
    }

    private static void assertInvalid(Runnable action) {
        try {
            action.run();
        } catch (IllegalArgumentException expected) {
            return;
        }
        throw new AssertionError("Expected IllegalArgumentException");
    }

    private static void run(String name, Runnable check) {
        try {
            check.run();
            passed++;
            System.out.println("PASS " + name);
        } catch (AssertionError | RuntimeException failure) {
            failed++;
            System.err.println("FAIL " + name + " - " + failure);
        }
    }
}
