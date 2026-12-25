package org.firstinspires.ftc.teamcode.biobuzz27.geometry;

/** Planar geometry of the rectangular four-wheel chassis, supplied by the caller. */
public final class RobotModel {
    public final double wheelbaseMeters;
    public final double trackWidthMeters;

    /** Floor projections of the wheel centers, in the robot frame. */
    public final Point2d frontLeftWheelCenter;
    public final Point2d frontRightWheelCenter;
    public final Point2d rearLeftWheelCenter;
    public final Point2d rearRightWheelCenter;

    /**
     * @param wheelbaseMeters front-to-rear distance between wheel centers
     * @param trackWidthMeters left-to-right distance between wheel centers
     */
    public RobotModel(double wheelbaseMeters, double trackWidthMeters) {
        double halfWheelbase = wheelbaseMeters / 2.0;
        double halfTrackWidth = trackWidthMeters / 2.0;
        if (!Double.isFinite(wheelbaseMeters) || halfWheelbase <= 0.0
                || !Double.isFinite(trackWidthMeters) || halfTrackWidth <= 0.0) {
            throw new IllegalArgumentException("Wheelbase and track width must be finite and positive");
        }

        this.wheelbaseMeters = wheelbaseMeters;
        this.trackWidthMeters = trackWidthMeters;
        frontLeftWheelCenter = new Point2d(halfWheelbase, halfTrackWidth);
        frontRightWheelCenter = new Point2d(halfWheelbase, -halfTrackWidth);
        rearLeftWheelCenter = new Point2d(-halfWheelbase, halfTrackWidth);
        rearRightWheelCenter = new Point2d(-halfWheelbase, -halfTrackWidth);
    }
}
