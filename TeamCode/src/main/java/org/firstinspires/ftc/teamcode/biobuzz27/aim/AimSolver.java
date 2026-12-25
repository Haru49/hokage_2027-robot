package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import java.util.Objects;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/** Stationary-shot geometry using only an estimate and an independently verified field target. */
public final class AimSolver {
    public enum Status { READY, NO_FRESH_POSE, NO_TRUSTED_TARGET, INVALID_GEOMETRY, OUTSIDE_TABLE,
        UNVERIFIED_REGION }

    public enum ShotReason {
        SOLUTION("計算上は入る"), NO_AIM("照準情報なし"), FIXED_PRESET("固定撃ち"),
        DIRECTLY_BELOW("真下で方位を決められない"), TOO_CLOSE("近すぎて開口の高さに届かない"),
        ABOVE_MAX_RPM("必要な回転数が上限を超える"), BELOW_MIN_RPM("必要な回転数が下限を下回る"),
        ENTRY_ANGLE("開口に入る向きが不足"), OPENING_MARGIN("開口を通る余裕が不足"),
        CELL_CLEARANCE("CELLのふちや壁とのすき間が不足");

        public final String label;

        ShotReason(String label) { this.label = label; }
    }

    public static final class Sample {
        public final double distanceMeters, hoodRadians, motorRpm;

        public Sample(double distanceMeters, double hoodRadians, double motorRpm) {
            if (!Double.isFinite(distanceMeters) || distanceMeters <= 0 || !Double.isFinite(hoodRadians)
                    || !Double.isFinite(motorRpm) || motorRpm <= 0) {
                throw new IllegalArgumentException("Invalid shot table sample");
            }
            this.distanceMeters = distanceMeters;
            this.hoodRadians = hoodRadians;
            this.motorRpm = motorRpm;
        }
    }

    public static final class Solution {
        public final Status status;
        public final double bearingRadians, distanceMeters, hoodRadians, motorRpm;

        /** False when the calculated shot is not expected to enter the opening. It can still be fired. */
        public final boolean expectedToEnter;
        public final ShotReason shotReason;
        public final boolean provisional;

        Solution(Status status, double bearing, double distance, double hood, double rpm) {
            this(status, bearing, distance, hood, rpm, status == Status.READY ? ShotReason.SOLUTION : ShotReason.NO_AIM,
                    false);
        }

        Solution(Status status, double bearing, double distance, double hood, double rpm, ShotReason reason,
                 boolean provisional) {
            this.status = status;
            shotReason = reason;
            this.provisional = provisional;
            expectedToEnter = hasShotSolution();
            bearingRadians = bearing;
            distanceMeters = distance;
            hoodRadians = hood;
            motorRpm = rpm;
        }

        public boolean hasShotSolution() {
            return shotReason == ShotReason.SOLUTION;
        }
    }

    /** Operator trim. The caller owns the step size; limits keep the result inside the mechanism. */
    public static Solution trimmed(Solution aim, double bearingOffset, double rpmOffset, double maximumMotorRpm) {
        if (aim == null || aim.status != Status.READY || (bearingOffset == 0 && rpmOffset == 0)) return aim;
        return new Solution(aim.status, aim.bearingRadians + bearingOffset, aim.distanceMeters, aim.hoodRadians,
                Math.max(1, Math.min(maximumMotorRpm, aim.motorRpm + rpmOffset)), aim.shotReason, aim.provisional);
    }

    /** 距離から決めた回転数とフードはそのままで、向きだけを機体から見た角度に決める。手動でタレットを向ける時に使う。 */
    public static Solution facing(Solution aim, double bearingRadians) {
        if (aim == null || aim.status != Status.READY || !Double.isFinite(bearingRadians)) return aim;
        return new Solution(aim.status, bearingRadians, aim.distanceMeters, aim.hoodRadians, aim.motorRpm,
                aim.shotReason, aim.provisional);
    }

    /** A sampled sector. Lower edges are included and upper edges are excluded. */
    public static final class Region {
        private final double near, far, left, right, hood, rpm;

        /** The azimuth is the field direction of the shot, in [-pi, pi]. Split at the seam. */
        public Region(double near, double far, double lowerAzimuth, double upperAzimuth,
                      double hoodRadians, double motorRpm) {
            if (!(near > 0 && near < far && Double.isFinite(far))
                    || !(lowerAzimuth >= -Math.PI && lowerAzimuth < upperAzimuth
                    && upperAzimuth <= Math.PI) || !Double.isFinite(hoodRadians)
                    || !(motorRpm > 0 && Double.isFinite(motorRpm))) {
                throw new IllegalArgumentException("Invalid shot region");
            }
            this.near = near;
            this.far = far;
            left = lowerAzimuth;
            right = upperAzimuth;
            hood = hoodRadians;
            rpm = motorRpm;
        }

        private boolean overlaps(Region other) {
            return near < other.far && other.near < far && left < other.right && other.left < right;
        }
    }

    private final Pose2d turretOriginInRobot;
    private final long maxPoseAgeNanos;
    private final Sample[] table;
    private final Region[] regions;
    private final double minimumHoodRadians, maximumHoodRadians, maximumMotorRpm;

    /**
     * Mount position is the turret axis, and mount yaw is the firing direction at encoder zero.
     * The calibrated table uses horizontal distance from that axis to the chosen target.
     * A table belongs to one target geometry and accounts for the release point.
     */
    public AimSolver(Pose2d turretOriginInRobot, long maxPoseAgeNanos, double minimumHoodRadians,
                     double maximumHoodRadians, double maximumMotorRpm, Sample... table) {
        this(turretOriginInRobot, maxPoseAgeNanos, minimumHoodRadians, maximumHoodRadians,
                maximumMotorRpm, table, null);
    }

    /** Use discrete verified regions. No interpolation is done between these regions. */
    public static AimSolver withRegions(Pose2d turretOriginInRobot, long maxPoseAgeNanos,
            double minimumHoodRadians, double maximumHoodRadians, double maximumMotorRpm,
            Region... regions) {
        return new AimSolver(turretOriginInRobot, maxPoseAgeNanos, minimumHoodRadians,
                maximumHoodRadians, maximumMotorRpm, null, Objects.requireNonNull(regions));
    }

    private AimSolver(Pose2d turretOriginInRobot, long maxPoseAgeNanos, double minimumHoodRadians,
            double maximumHoodRadians, double maximumMotorRpm, Sample[] table, Region[] regions) {
        if (maxPoseAgeNanos <= 0 || !Double.isFinite(minimumHoodRadians)
                || !Double.isFinite(maximumHoodRadians) || minimumHoodRadians > maximumHoodRadians
                || !Double.isFinite(maximumMotorRpm) || maximumMotorRpm <= 0
                || (regions == null && (table == null || table.length < 2))) {
            throw new IllegalArgumentException("Invalid aim limits or missing distance interval");
        }
        this.turretOriginInRobot = Objects.requireNonNull(turretOriginInRobot);
        this.maxPoseAgeNanos = maxPoseAgeNanos;
        this.minimumHoodRadians = minimumHoodRadians;
        this.maximumHoodRadians = maximumHoodRadians;
        this.maximumMotorRpm = maximumMotorRpm;
        this.table = table == null ? null : table.clone();
        this.regions = regions == null ? null : regions.clone();
        if (this.regions != null) {
            for (int i = 0; i < this.regions.length; i++) {
                Region region = this.regions[i];
                if (region == null || region.hood < minimumHoodRadians || region.hood > maximumHoodRadians
                        || region.rpm > maximumMotorRpm) {
                    throw new IllegalArgumentException("Shot region is outside configured limits");
                }
                for (int j = 0; j < i; j++) {
                    if (region.overlaps(this.regions[j])) {
                        throw new IllegalArgumentException("Shot regions must not overlap");
                    }
                }
            }
            return;
        }
        double previous = 0;
        for (Sample sample : this.table) {
            if (sample == null || sample.distanceMeters <= previous || sample.hoodRadians < minimumHoodRadians
                    || sample.hoodRadians > maximumHoodRadians || sample.motorRpm > maximumMotorRpm) {
                throw new IllegalArgumentException("Shot table must be ordered and within configured limits");
            }
            previous = sample.distanceMeters;
        }
    }

    /** Explicit robot-relative setpoint. The caller decides whether fixed mode is permitted. */
    public Solution fixedInRobot(double bearingRadians, double hoodRadians, double motorRpm) {
        if (!Double.isFinite(bearingRadians) || Math.abs(bearingRadians) > Math.PI
                || !Double.isFinite(hoodRadians) || hoodRadians < minimumHoodRadians
                || hoodRadians > maximumHoodRadians || !(motorRpm > 0 && motorRpm <= maximumMotorRpm)) {
            return failure(Status.INVALID_GEOMETRY, Double.NaN, Double.NaN);
        }
        return new Solution(Status.READY, bearingRadians, Double.NaN, hoodRadians, motorRpm, ShotReason.FIXED_PRESET, true);
    }

    /** Pass null target unless the intended opening location is independently known. */
    public Solution solve(long nowNanos, Pose2d fieldEstimate, Long lastPinpointNanos, Point2d trustedTarget) {
        if (fieldEstimate == null || lastPinpointNanos == null || nowNanos - lastPinpointNanos < 0
                || nowNanos - lastPinpointNanos > maxPoseAgeNanos) {
            return failure(Status.NO_FRESH_POSE, Double.NaN, Double.NaN);
        }
        if (trustedTarget == null) return failure(Status.NO_TRUSTED_TARGET, Double.NaN, Double.NaN);

        Point2d target;
        Pose2d turretInField;
        try {
            turretInField = CoordinateTransform.robotToField(fieldEstimate, turretOriginInRobot);
            target = CoordinateTransform.fieldToRobot(turretInField, trustedTarget);
        } catch (IllegalArgumentException invalidCoordinates) {
            return failure(Status.INVALID_GEOMETRY, Double.NaN, Double.NaN);
        }
        double distance = Math.hypot(target.xMeters, target.yMeters);
        if (!Double.isFinite(distance) || distance <= 1e-9) {
            return failure(Status.INVALID_GEOMETRY, Double.NaN, distance);
        }
        double bearing = Math.atan2(target.yMeters, target.xMeters);
        if (regions != null) {
            double azimuth = Math.atan2(trustedTarget.yMeters - turretInField.position.yMeters,
                    trustedTarget.xMeters - turretInField.position.xMeters);
            if (azimuth == Math.PI) azimuth = -Math.PI;
            for (Region region : regions) {
                if (distance >= region.near && distance < region.far
                        && azimuth >= region.left && azimuth < region.right) {
                    return new Solution(Status.READY, bearing, distance, region.hood, region.rpm);
                }
            }
            return failure(Status.UNVERIFIED_REGION, bearing, distance);
        }
        if (distance < table[0].distanceMeters || distance > table[table.length - 1].distanceMeters) {
            return failure(Status.OUTSIDE_TABLE, bearing, distance);
        }

        int index = 1;
        while (distance > table[index].distanceMeters) index++;
        Sample low = table[index - 1], high = table[index];
        double fraction = (distance - low.distanceMeters) / (high.distanceMeters - low.distanceMeters);
        return new Solution(Status.READY, bearing, distance,
                interpolate(low.hoodRadians, high.hoodRadians, fraction),
                interpolate(low.motorRpm, high.motorRpm, fraction));
    }

    private static double interpolate(double low, double high, double fraction) {
        return (1 - fraction) * low + fraction * high;
    }

    private static Solution failure(Status status, double bearing, double distance) {
        return new Solution(status, bearing, distance, Double.NaN, Double.NaN);
    }
}
