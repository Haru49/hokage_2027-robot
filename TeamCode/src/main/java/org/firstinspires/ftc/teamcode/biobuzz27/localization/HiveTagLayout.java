package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.Map;
import java.util.TreeMap;

import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;

/**
 * AprilTags on one HIVE move when it tips. Each tag has a known position at both ends of the tilt.
 * The measured tag height tells which end it is at, without using the estimated robot position.
 * While the HIVE swings, or before two steady observations agree, no tag is trusted.
 */
public final class HiveTagLayout implements AprilTagCorrection.GoalLayout {
    private static final int UNKNOWN = -1;
    private final Map<Integer, GoalTag[]> tags = new TreeMap<>();
    private final double endToleranceMeters, steadyMeters;
    private final long steadyWindowNanos;
    private Long lastCapture, confirmedAt;
    private double lastDifference;
    private int lastEnd = UNKNOWN, confirmedEnd = UNKNOWN;

    public HiveTagLayout(double endToleranceMeters, double steadyMeters, long steadyWindowNanos) {
        if (!(endToleranceMeters > 0) || !(steadyMeters > 0) || steadyWindowNanos <= 0) {
            throw new IllegalArgumentException("Invalid HIVE tag limits");
        }
        this.endToleranceMeters = endToleranceMeters;
        this.steadyMeters = steadyMeters;
        this.steadyWindowNanos = steadyWindowNanos;
    }

    /** End 0 is the starting tilt and end 1 is the tipped one. */
    public HiveTagLayout add(int id, GoalTag start, GoalTag tipped) {
        if (Math.abs(start.heightMeters - tipped.heightMeters) <= 2 * endToleranceMeters) {
            throw new IllegalArgumentException("Tag heights cannot tell the two ends apart");
        }
        tags.put(id, new GoalTag[] {start, tipped});
        return this;
    }

    /** Without a height the end is unknown, so the tag is not trusted. */
    @Override public GoalTag trustedGoal(int id, long captureNanos) {
        return null;
    }

    @Override public GoalTag trustedGoal(int id, long captureNanos, double measuredHeightMeters) {
        GoalTag[] ends = tags.get(id);
        if (ends == null) return null;
        int end = UNKNOWN;
        for (int i = 0; i < ends.length; i++) {
            if (Math.abs(measuredHeightMeters - ends[i].heightMeters) <= endToleranceMeters) end = i;
        }
        // A pair captured together shares the previous observation, so compare with an earlier image only.
        boolean samePicture = lastCapture != null && captureNanos == lastCapture;
        // Tags on opposite sides have different heights, so compare the difference from each tag's own end height.
        double difference = end == UNKNOWN ? Double.NaN : measuredHeightMeters - ends[end].heightMeters;
        boolean steady = end != UNKNOWN && end == lastEnd && Math.abs(difference - lastDifference) <= steadyMeters
                && (samePicture ? confirmedAt != null && confirmedAt == captureNanos
                : lastCapture != null && captureNanos > lastCapture && captureNanos - lastCapture <= steadyWindowNanos);
        if (!samePicture) {
            lastCapture = captureNanos;
            lastDifference = difference;
            lastEnd = end;
        }
        if (!steady) {
            if (end == UNKNOWN) confirmedEnd = UNKNOWN;
            return null;
        }
        confirmedAt = captureNanos;
        confirmedEnd = end;
        return ends[end];
    }

    /** 0 or 1 after steady observations, -1 when unknown. Callers decide how long to rely on it. */
    public int confirmedEnd() { return confirmedEnd; }

    public Long confirmedAtNanos() { return confirmedAt; }
}
