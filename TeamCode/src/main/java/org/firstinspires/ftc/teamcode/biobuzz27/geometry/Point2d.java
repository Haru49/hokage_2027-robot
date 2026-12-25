package org.firstinspires.ftc.teamcode.biobuzz27.geometry;

/** Immutable horizontal point in metres. The method using it specifies its frame. */
public final class Point2d {
    public final double xMeters;
    public final double yMeters;

    public Point2d(double xMeters, double yMeters) {
        if (!Double.isFinite(xMeters) || !Double.isFinite(yMeters)) {
            throw new IllegalArgumentException("Point coordinates must be finite");
        }
        this.xMeters = xMeters;
        this.yMeters = yMeters;
    }
}
