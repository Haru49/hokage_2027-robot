package org.firstinspires.ftc.teamcode.biobuzz27.localization;

/** Sensor values shared by the robot and simulator. All times, including camera exposure, are System.nanoTime(). */
public final class LocalizationInputs {
    private LocalizationInputs() {
    }

    public static final class PinpointSample {
        public final long timeNanos;
        public final double xMeters;
        public final double yMeters;
        public final double headingRadians;

        /**
         * Cumulative pose of the four-wheel center in the device's unchanged odometry frame.
         * At device yaw zero its axes are forward and left. Heading increases to the left.
         * Configure pod offsets for this tracking point in the device, before sampling.
         */
        public PinpointSample(long timeNanos, double xMeters, double yMeters, double headingRadians) {
            this.timeNanos = timeNanos;
            this.xMeters = xMeters;
            this.yMeters = yMeters;
            this.headingRadians = headingRadians;
        }
    }

    public static final class TagObservation {
        public final long captureNanos;
        public final int id;
        public final double rightMeters;
        public final double downMeters;
        public final double depthMeters;
        public final double reprojectionRmsPixels;

        /** Optical-frame displacement from the lens center to the tag center (right, down, forward). */
        public TagObservation(long captureNanos, int id, double rightMeters, double downMeters,
                double depthMeters, double reprojectionRmsPixels) {
            this.captureNanos = captureNanos;
            this.id = id;
            this.rightMeters = rightMeters;
            this.downMeters = downMeters;
            this.depthMeters = depthMeters;
            this.reprojectionRmsPixels = reprojectionRmsPixels;
        }
    }
}
