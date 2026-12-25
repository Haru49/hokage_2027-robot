package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Deque;
import java.util.HashMap;
import java.util.HashSet;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;
import java.util.Set;
import java.util.TreeMap;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;

/** Camera experiment only. Owns a Pinpoint-only estimate. Endpoint candidates do not certify rest. */
public final class HiveTiltExperiment {
    public enum Result { MINUS_30_CANDIDATE, PLUS_30_CANDIDATE, WAITING_FOR_STABILITY, NO_ODOMETRY, BAD_TIME,
        INSUFFICIENT_TAGS, BOTH_PLAUSIBLE, NEITHER_PLAUSIBLE, INSUFFICIENT_MARGIN,
        MOTION_OR_NOISE, INSUFFICIENT_MOTION_GEOMETRY }

    public static final class TagPositions {
        final Point2d minus, plus;
        final double minusHeight, plusHeight;

        public TagPositions(Point2d minus, double minusHeight, Point2d plus, double plusHeight) {
            if (!Double.isFinite(minusHeight) || !Double.isFinite(plusHeight)) {
                throw new IllegalArgumentException("Invalid tag height");
            }
            this.minus = Objects.requireNonNull(minus);
            this.plus = Objects.requireNonNull(plus);
            this.minusHeight = minusHeight;
            this.plusHeight = plusHeight;
        }
    }

    private static final int MIN_TAGS = 2;
    private static final int STABLE_FRAMES = 7;
    private static final int AVERAGE_FRAMES = 3;
    private static final long MAX_OBSERVATION_AGE = 120_000_000L;
    private static final long MAX_ODOMETRY_GAP = 60_000_000L;
    private static final long MAX_FRAME_GAP = 80_000_000L;
    private static final long MIN_STABLE_SPAN = 320_000_000L;
    private static final long MOTION_WINDOW = 400_000_000L;
    private static final double MAX_TAG_RESIDUAL = .11;
    private static final double MAX_RMS_RESIDUAL = .09;
    private static final double MIN_SEPARATION = .055;
    private static final double MAX_CHANGE_PER_FRAME = .035;
    private static final double MAX_MOTION_SPAN = Math.toRadians(.7);
    private static final double MIN_TAG_LEVER_ARM = .05;

    private static final class MotionFrame {
        final long exposure;
        final Map<Integer, Double> angularOffsets;

        MotionFrame(long exposure, Map<Integer, Double> angularOffsets) {
            this.exposure = exposure;
            this.angularOffsets = angularOffsets;
        }
    }

    private final PoseEstimator raw;
    private final Pose2d cameraInRobot;
    private final double height, pitchCos, pitchSin;
    private final Map<Integer, TagPositions> positions;
    private final NavigableMap<Long, Pose2d> history = new TreeMap<>();
    private final Deque<MotionFrame> motion = new ArrayDeque<>();
    private Long latestFrame;
    private Result candidate;
    private double lastResidual;

    /** Model camera roll is zero, pitch is up-positive, and translations are in metres. */
    public HiveTiltExperiment(Pose2d knownStartingPose, Pose2d cameraInRobot, double cameraHeight,
                              double pitchRadians, Map<Integer, TagPositions> positions) {
        if (!Double.isFinite(cameraHeight) || cameraHeight <= 0
                || !Double.isFinite(pitchRadians) || Math.abs(pitchRadians) > Math.PI/2) {
            throw new IllegalArgumentException("Invalid camera mount");
        }
        raw = new PoseEstimator(knownStartingPose);
        this.cameraInRobot = Objects.requireNonNull(cameraInRobot);
        height = cameraHeight;
        pitchCos = Math.cos(pitchRadians);
        pitchSin = Math.sin(pitchRadians);
        this.positions = new TreeMap<>(positions);
    }

    public void updatePinpoint(long now, PinpointSample sample) {
        Long previous = raw.lastPinpointTimeNanos();
        raw.update(now, sample, null);
        Long accepted = raw.lastPinpointTimeNanos();
        if (accepted == null || accepted.equals(previous)) return;
        history.put(accepted, raw.pose());
        Long boundary = history.floorKey(now - MAX_OBSERVATION_AGE);
        if (boundary != null) history.headMap(boundary, false).clear();
    }

    /** Call once per received camera frame, including a frame with no usable tags. */
    public Result observe(long now, long exposure, TagObservation... observations) {
        if (now - exposure < 0 || now - exposure > MAX_OBSERVATION_AGE
                || (latestFrame != null && exposure <= latestFrame)) {
            return reject(Result.BAD_TIME);
        }
        if (latestFrame != null && exposure - latestFrame > MAX_FRAME_GAP) motion.clear();
        latestFrame = exposure;
        Pose2d atCapture = rawAt(exposure, now);
        if (atCapture == null) return reject(Result.NO_ODOMETRY);

        Pose2d camera = CoordinateTransform.robotToField(atCapture, cameraInRobot);
        Set<Integer> used = new HashSet<>();
        Map<Integer, Double> minusOffsets = new HashMap<>(), plusOffsets = new HashMap<>();
        double minusSum = 0, plusSum = 0, minusMax = 0, plusMax = 0;
        for (TagObservation sight : observations) {
            if (sight == null || sight.captureNanos != exposure || !usable(sight)) continue;
            TagPositions tag = positions.get(sight.id);
            if (tag == null) continue;
            if (!used.add(sight.id)) return reject(Result.INSUFFICIENT_TAGS);
            double minus = residual(camera, tag.minus, tag.minusHeight, sight);
            double plus = residual(camera, tag.plus, tag.plusHeight, sight);
            minusSum += minus * minus;
            plusSum += plus * plus;
            minusMax = Math.max(minusMax, minus);
            plusMax = Math.max(plusMax, plus);
            angularOffsets(camera, tag, sight, minusOffsets, plusOffsets);
        }
        if (used.size() < MIN_TAGS) return reject(Result.INSUFFICIENT_TAGS);

        double minusRms = Math.sqrt(minusSum / used.size());
        double plusRms = Math.sqrt(plusSum / used.size());
        boolean minusFits = minusMax <= MAX_TAG_RESIDUAL && minusRms <= MAX_RMS_RESIDUAL;
        boolean plusFits = plusMax <= MAX_TAG_RESIDUAL && plusRms <= MAX_RMS_RESIDUAL;
        if (minusFits && plusFits) return reject(Result.BOTH_PLAUSIBLE);
        if (!minusFits && !plusFits) return reject(Result.NEITHER_PLAUSIBLE);
        double fit = minusFits ? minusRms : plusRms;
        double alternative = minusFits ? plusRms : minusRms;
        if (alternative - fit < MIN_SEPARATION) return reject(Result.INSUFFICIENT_MARGIN);

        Result next = minusFits ? Result.MINUS_30_CANDIDATE : Result.PLUS_30_CANDIDATE;
        if (next != candidate || Math.abs(fit - lastResidual) > MAX_CHANGE_PER_FRAME) motion.clear();
        candidate = next;
        lastResidual = fit;
        motion.addLast(new MotionFrame(exposure, minusFits ? minusOffsets : plusOffsets));
        while (exposure - motion.getFirst().exposure > MOTION_WINDOW) motion.removeFirst();
        if (motion.size() < STABLE_FRAMES || exposure - motion.getFirst().exposure < MIN_STABLE_SPAN) {
            return Result.WAITING_FOR_STABILITY;
        }
        return endpointWithLowObservedMotion(next);
    }

    private Result reject(Result result) {
        motion.clear();
        return result;
    }

    private void angularOffsets(Pose2d camera, TagPositions tag, TagObservation sight,
                                Map<Integer, Double> minus, Map<Integer, Double> plus) {
        double chordY = tag.plus.yMeters - tag.minus.yMeters;
        double chordZ = tag.plusHeight - tag.minusHeight;
        double radius = Math.hypot(chordY, chordZ);
        if (radius < MIN_TAG_LEVER_ARM) return;

        double forward = pitchCos*sight.depthMeters + pitchSin*sight.downMeters;
        double worldY = camera.position.yMeters + Math.sin(camera.headingRadians)*forward
                - Math.cos(camera.headingRadians)*sight.rightMeters;
        double worldZ = height + pitchSin*sight.depthMeters - pitchCos*sight.downMeters;
        minus.put(sight.id, angularOffset(worldY-tag.minus.yMeters, worldZ-tag.minusHeight,
                chordY, chordZ, -.5, radius));
        plus.put(sight.id, angularOffset(worldY-tag.plus.yMeters, worldZ-tag.plusHeight,
                chordY, chordZ, .5, radius));
    }

    // The chord spans 60 degrees, so its length equals the circle radius. Rotating it
    // by +/-30 degrees gives the tangent at each endpoint in the field YZ plane.
    private static double angularOffset(double dy, double dz, double chordY, double chordZ,
                                        double sine, double radius) {
        double cosine = Math.sqrt(.75);
        return (dy*(cosine*chordY-sine*chordZ) + dz*(sine*chordY+cosine*chordZ))/(radius*radius);
    }

    private Result endpointWithLowObservedMotion(Result endpoint) {
        Set<Integer> common = new HashSet<>(motion.getFirst().angularOffsets.keySet());
        for (MotionFrame frame : motion) common.retainAll(frame.angularOffsets.keySet());
        if (common.size() < MIN_TAGS) return Result.INSUFFICIENT_MOTION_GEOMETRY;

        List<MotionFrame> frames = new ArrayList<>(motion);
        double minimum = Double.POSITIVE_INFINITY, maximum = Double.NEGATIVE_INFINITY;
        for (int first = 0; first <= frames.size()-AVERAGE_FRAMES; first++) {
            double sum = 0;
            for (int i = first; i < first+AVERAGE_FRAMES; i++) {
                for (int tag : common) sum += frames.get(i).angularOffsets.get(tag);
            }
            double mean = sum/(AVERAGE_FRAMES*common.size());
            minimum = Math.min(minimum, mean);
            maximum = Math.max(maximum, mean);
        }
        // An endpoint label is evidence of a fit and low observed motion, not proof of rest.
        // Camera calibration error and sub-resolution motion can be indistinguishable.
        return maximum - minimum > MAX_MOTION_SPAN ? Result.MOTION_OR_NOISE : endpoint;
    }

    /** Raw interpolation uses samples bracketing this exposure and the shortest yaw delta. */
    private Pose2d rawAt(long exposure, long now) {
        if (history.isEmpty() || now < history.lastKey() || now - history.lastKey() > MAX_ODOMETRY_GAP) return null;
        Map.Entry<Long, Pose2d> before = history.floorEntry(exposure);
        Map.Entry<Long, Pose2d> after = history.ceilingEntry(exposure);
        if (before == null || after == null || after.getKey() - before.getKey() > MAX_ODOMETRY_GAP) return null;
        if (before.getKey().equals(after.getKey())) return before.getValue();

        double fraction = (double) (exposure - before.getKey()) / (after.getKey() - before.getKey());
        Pose2d a = before.getValue(), b = after.getValue();
        double turn = CoordinateTransform.fieldToRobot(a, b).headingRadians;
        return new Pose2d(new Point2d(a.position.xMeters + fraction*(b.position.xMeters - a.position.xMeters),
                a.position.yMeters + fraction*(b.position.yMeters - a.position.yMeters)),
                a.headingRadians + fraction*turn);
    }

    private static boolean usable(TagObservation sight) {
        return sight.depthMeters > 0 && sight.reprojectionRmsPixels >= 0 && sight.reprojectionRmsPixels <= 2
                && Math.hypot(Math.hypot(sight.rightMeters, sight.downMeters), sight.depthMeters) <= 2.5;
    }

    private double residual(Pose2d camera, Point2d center, double tagHeight, TagObservation sight) {
        Point2d horizontal = CoordinateTransform.fieldToRobot(camera, center);
        double up = tagHeight - height;
        double depth = pitchCos*horizontal.xMeters + pitchSin*up;
        if (depth <= 0) return Double.POSITIVE_INFINITY;
        double right = -horizontal.yMeters;
        double down = pitchSin*horizontal.xMeters - pitchCos*up;
        return Math.hypot(Math.hypot(right - sight.rightMeters, down - sight.downMeters),
                depth - sight.depthMeters);
    }
}
