package org.firstinspires.ftc.teamcode.biobuzz27.geometry;

import java.util.Objects;

/** Immutable position and direction. Heading is measured from the frame's +X toward +Y. */
public final class Pose2d {
    public final Point2d position;

    /** Radians in [-pi, pi). Both signs of 180 degrees are represented by -pi. */
    public final double headingRadians;

    public Pose2d(Point2d position, double headingRadians) {
        this.position = Objects.requireNonNull(position, "position");
        this.headingRadians = normalizeRadians(headingRadians);
    }

    private static double normalizeRadians(double headingRadians) {
        if (!Double.isFinite(headingRadians)) {
            throw new IllegalArgumentException("Heading must be finite");
        }

        double fullTurn = 2 * Math.PI;
        double wrapped = headingRadians % fullTurn;
        if (wrapped >= Math.PI) {
            return wrapped - fullTurn;
        }
        if (wrapped < -Math.PI) {
            return wrapped + fullTurn;
        }
        return wrapped == 0.0 ? 0.0 : wrapped;
    }
}
