package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.Objects;
import java.util.TreeMap;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;

/** Single-loop estimator. The device must keep its own odometry frame throughout this session. */
public final class PoseEstimator {
    public enum TagResult {
        NONE, DISABLED, FUTURE, STALE, REPEATED_OR_OUT_OF_ORDER, NO_PINPOINT_HISTORY,
        UNTRUSTED_GOAL, INVALID_MEASUREMENT, QUALITY_GATE, POSITION_JUMP, APPLIED, RELOCATED,
        RECOVERY_MOVING, RECOVERY_NEEDS_PAIR, RECOVERY_AMBIGUOUS, RECOVERED,
        NO_TURRET_ANGLE, VALID, CONFLICT
    }

    public enum FusionSource { NONE, FRONT, REAR, BOTH, CONFLICT }

    public static final class FusionResult {
        public final TagResult front, rear, result;
        public final FusionSource source;
        public final int frontId, rearId;
        public final double disagreementMeters;

        private FusionResult(Candidate front, Candidate rear, TagResult result, FusionSource source, double disagreement) {
            this.front = front.result;
            this.rear = rear.result;
            frontId = front.id;
            rearId = rear.id;
            this.result = result;
            this.source = source;
            disagreementMeters = disagreement;
        }
    }

    private static final class Candidate {
        final TagResult result;
        final int id;
        final Point2d residual;

        Candidate(TagResult result, int id, Point2d residual) {
            this.result = result;
            this.id = id;
            this.residual = residual;
        }
    }

    private Pose2d fieldAnchor;
    private Pose2d recoveredPose;
    private Long recoveredAt;
    private final AprilTagCorrection correction;
    private final NavigableMap<Long, Pose2d> history = new TreeMap<>();
    private Pose2d initialDevicePose;
    private long lastPinpointTime;
    private Long lastTagTime;
    private Pose2d pinpointPose;
    private Point2d fieldOffset = new Point2d(0, 0);
    private TagResult tagResult = TagResult.NONE;
    // Tags that repeatedly show the same large difference mean the estimate is wrong, not the tags.
    private static final int JUMPS_TO_ACCEPT = 5;
    private static final double SAME_JUMP_METERS = .08;
    private Point2d jump;
    private int jumpCount;
    private int odometryRestarts;

    /** With no explicit camera policy, use Pinpoint only. */
    public PoseEstimator(Pose2d startingFieldPose) {
        this(startingFieldPose, null);
    }

    public PoseEstimator(Pose2d startingFieldPose, AprilTagCorrection correction) {
        this.fieldAnchor = Objects.requireNonNull(startingFieldPose, "startingFieldPose");
        this.correction = correction;
    }

    public void update(long nowNanos, PinpointSample pinpoint, TagObservation tag) {
        updatePinpoint(nowNanos, pinpoint);
        tagResult = applyTag(nowNanos, tag, correction);
    }

    /** One more tag from a camera with its own mounting. Call after update in the same loop. */
    public TagResult observe(long nowNanos, TagObservation tag, AprilTagCorrection camera) {
        return tagResult = applyTag(nowNanos, tag, camera);
    }

    /**
     * 別々の撮影時刻で測った位置差を共通のPinpoint座標へそろえる。
     * 両方が妥当なら2つの位置差を比較し、合う場合だけ平均にゲインを1回掛ける。
     * 各リストは同じ画像の検出で、カメラ姿勢はその画像の撮影時刻に合わせて渡す。
     */
    public FusionResult observePair(long now, List<TagObservation> front, AprilTagCorrection frontCamera,
                                    List<TagObservation> rear, AprilTagCorrection rearCamera, double maxDisagreement) {
        Candidate a = candidate(now, front, frontCamera);
        Candidate b = candidate(now, rear, rearCamera);
        double disagreement = Double.NaN;
        markFrames(now, front, rear);
        if (a.residual != null && b.residual != null) {
            disagreement = Math.hypot(a.residual.xMeters - b.residual.xMeters, a.residual.yMeters - b.residual.yMeters);
            if (disagreement > maxDisagreement || disagreeOnHiveEnd(frontCamera, rearCamera)) {
                jump = null;
                return new FusionResult(a, b, tagResult = TagResult.CONFLICT, FusionSource.CONFLICT, disagreement);
            }
            Point2d mean = new Point2d((a.residual.xMeters + b.residual.xMeters) / 2,
                    (a.residual.yMeters + b.residual.yMeters) / 2);
            return new FusionResult(a, b, tagResult = applyResidual(mean, frontCamera), FusionSource.BOTH, disagreement);
        }
        if (a.residual != null || b.residual != null) {
            boolean useFront = a.residual != null;
            tagResult = applyResidual(useFront ? a.residual : b.residual, useFront ? frontCamera : rearCamera);
            return new FusionResult(a, b, tagResult, useFront ? FusionSource.FRONT : FusionSource.REAR, disagreement);
        }
        return new FusionResult(a, b, tagResult = TagResult.NONE, FusionSource.NONE, disagreement);
    }

    private boolean disagreeOnHiveEnd(AprilTagCorrection a, AprilTagCorrection b) {
        int front = a.confirmedHiveEnd();
        int rear = b.confirmedHiveEnd();
        return front >= 0 && rear >= 0 && front != rear;
    }

    private void markFrames(long now, List<TagObservation> front, List<TagObservation> rear) {
        for (long capture : new long[] {frameTime(front), frameTime(rear)}) {
            if (capture != Long.MIN_VALUE && capture <= now && (lastTagTime == null || capture > lastTagTime)) {
                lastTagTime = capture;
            }
        }
    }

    private Candidate candidate(long now, List<TagObservation> tags, AprilTagCorrection camera) {
        if (tags.isEmpty()) return new Candidate(TagResult.NONE, -1, null);
        if (camera == null) return new Candidate(TagResult.NO_TURRET_ANGLE, -1, null);
        long capture = frameTime(tags);
        if (capture > now) return new Candidate(TagResult.FUTURE, -1, null);
        if (capture < now - camera.maxAgeNanos) return new Candidate(TagResult.STALE, -1, null);
        if (lastTagTime != null && capture <= lastTagTime) return new Candidate(TagResult.REPEATED_OR_OUT_OF_ORDER, -1, null);
        Pose2d atCapture = pinpointAt(capture);
        if (atCapture == null || lastPinpointTime < now - camera.maxPinpointGapNanos) {
            return new Candidate(TagResult.NO_PINPOINT_HISTORY, -1, null);
        }
        Candidate best = new Candidate(TagResult.UNTRUSTED_GOAL, -1, null);
        double depth = Double.POSITIVE_INFINITY;
        for (TagObservation tag : tags) {
            if (tag.captureNanos != capture || !camera.validMeasurement(tag)) continue;
            GoalTag goal = camera.trustedGoal(tag);
            if (goal == null || tag.depthMeters >= depth) continue;
            if (!camera.plausibleMeasurement(tag, goal)) {
                if (best.residual == null) best = new Candidate(TagResult.QUALITY_GATE, tag.id, null);
                continue;
            }
            Point2d measured = camera.robotPosition(tag, goal, atCapture.headingRadians);
            Point2d predicted = withOffset(atCapture.position);
            best = new Candidate(TagResult.VALID, tag.id,
                    new Point2d(measured.xMeters - predicted.xMeters, measured.yMeters - predicted.yMeters));
            depth = tag.depthMeters;
        }
        return best;
    }

    private static long frameTime(List<TagObservation> tags) {
        return tags.isEmpty() ? Long.MIN_VALUE : tags.get(0).captureNanos;
    }

    /** Odometry without tag or wall corrections, so its change is only real motion. Null before the first sample. */
    public Pose2d odometryPose() {
        return pinpointPose;
    }

    /**
     * odometryPose() を数え直した回数。数え直すと、それまでのタグや壁での補正が odometryPose() に入り、
     * 機体が動いていなくても値が変わる。この数が変わったら、前の odometryPose() と比べてはいけない。
     */
    public int odometryRestarts() {
        return odometryRestarts;
    }

    /** Operator confirmed the robot is at this known field pose. The next odometry sample continues from it. */
    public void resetTo(Pose2d knownFieldPose) {
        fieldAnchor = Objects.requireNonNull(knownFieldPose, "knownFieldPose");
        fieldOffset = new Point2d(0, 0);
        initialDevicePose = null;
        pinpointPose = null;
        odometryRestarts++;
        history.clear();
        invalidateRecovery();
    }

    /**
     * The robot is pressed on a wall, so its position on that axis is known. NaN leaves an axis unchanged.
     * A difference above the limit means it is probably not that wall, and is ignored.
     */
    public boolean touchWall(double xMeters, double yMeters, double maxDifference) {
        if (pinpointPose == null) return false;
        Point2d here = withOffset(pinpointPose.position);
        double dx = Double.isNaN(xMeters) ? 0 : xMeters - here.xMeters;
        double dy = Double.isNaN(yMeters) ? 0 : yMeters - here.yMeters;
        if (!(Math.abs(dx) <= maxDifference && Math.abs(dy) <= maxDifference)) return false;
        fieldOffset = new Point2d(fieldOffset.xMeters + dx, fieldOffset.yMeters + dy);
        return true;
    }

    /** Estimated center in field coordinates. Holds the prior or last pose through missing samples. */
    public Pose2d pose() {
        if (recoveredPose != null) return recoveredPose;
        if (pinpointPose == null) {
            return fieldAnchor;
        }
        return new Pose2d(withOffset(pinpointPose.position), pinpointPose.headingRadians);
    }

    public TagResult lastTagResult() {
        return tagResult;
    }

    /** Null until the first valid sample. Callers can distinguish a held pose from fresh odometry. */
    public Long lastPinpointTimeNanos() {
        return pinpointPose == null ? null : lastPinpointTime;
    }

    /** Estimate field position and yaw only from a stationary, simultaneous calibrated tag pair.
     * The caller must supply independent, trusted field poses for both tag IDs at exposure.
     */
    public TagResult recoverStationary(long now, long stationarySince, TagObservation first, TagObservation second) {
        return recoverStationary(now, stationarySince, first, second, correction);
    }

    public TagResult recoverStationary(long now, long stationarySince, TagObservation first, TagObservation second,
                                       AprilTagCorrection correction) {
        Recovery recovery = recovery(now, stationarySince, first, second, correction);
        if (first != null && recovery.result != TagResult.REPEATED_OR_OUT_OF_ORDER
                && recovery.result != TagResult.FUTURE && recovery.result != TagResult.STALE
                && recovery.result != TagResult.DISABLED && recovery.result != TagResult.RECOVERY_MOVING
                && recovery.result != TagResult.RECOVERY_NEEDS_PAIR) lastTagTime = first.captureNanos;
        if (recovery.pose != null) acceptRecovery(recovery.pose, first.captureNanos);
        return tagResult = recovery.result;
    }

    private static final class Recovery {
        final TagResult result;
        final Pose2d pose;

        Recovery(TagResult result, Pose2d pose) {
            this.result = result;
            this.pose = pose;
        }
    }

    /** 停止中の明示リセットも、前後で測れた時は両方を照合してから一度だけ反映する。 */
    public FusionResult recoverPair(long now, long stationarySince, List<TagObservation> front,
                                    AprilTagCorrection frontCamera, List<TagObservation> rear,
                                    AprilTagCorrection rearCamera, double maxDisagreement, double maxYawDisagreement) {
        Recovery a = recovery(now, stationarySince, front, frontCamera);
        Recovery b = recovery(now, stationarySince, rear, rearCamera);
        Candidate frontResult = new Candidate(a.result, recoveryId(front, a), null);
        Candidate rearResult = new Candidate(b.result, recoveryId(rear, b), null);
        markFrames(now, front, rear);
        double disagreement = Double.NaN;
        if (a.pose != null && b.pose != null) {
            disagreement = Math.hypot(a.pose.position.xMeters - b.pose.position.xMeters,
                    a.pose.position.yMeters - b.pose.position.yMeters);
            double turn = CoordinateTransform.fieldToRobot(a.pose, b.pose).headingRadians;
            if (disagreement > maxDisagreement || Math.abs(wrapped(turn)) > maxYawDisagreement
                    || disagreeOnHiveEnd(frontCamera, rearCamera)) {
                return new FusionResult(frontResult, rearResult, tagResult = TagResult.CONFLICT, FusionSource.CONFLICT,
                        disagreement);
            }
            acceptRecovery(new Pose2d(new Point2d((a.pose.position.xMeters + b.pose.position.xMeters) / 2,
                    (a.pose.position.yMeters + b.pose.position.yMeters) / 2),
                    wrapped(a.pose.headingRadians + wrapped(turn) / 2)), Math.max(frameTime(front), frameTime(rear)));
            return new FusionResult(frontResult, rearResult, tagResult = TagResult.RECOVERED, FusionSource.BOTH, disagreement);
        }
        if (a.pose != null || b.pose != null) {
            boolean useFront = a.pose != null;
            acceptRecovery(useFront ? a.pose : b.pose, frameTime(useFront ? front : rear));
            return new FusionResult(frontResult, rearResult, tagResult = TagResult.RECOVERED,
                    useFront ? FusionSource.FRONT : FusionSource.REAR, disagreement);
        }
        return new FusionResult(frontResult, rearResult, tagResult = TagResult.NONE, FusionSource.NONE, disagreement);
    }

    private static int recoveryId(List<TagObservation> tags, Recovery recovery) {
        return recovery.pose == null ? -1 : tags.get(0).id;
    }

    private Recovery recovery(long now, long stationarySince, List<TagObservation> tags, AprilTagCorrection camera) {
        if (tags.isEmpty()) return new Recovery(TagResult.NONE, null);
        if (camera == null) return new Recovery(TagResult.NO_TURRET_ANGLE, null);
        TagObservation left = tags.get(0), right = left;
        for (TagObservation tag : tags) {
            if (tag.rightMeters < left.rightMeters) left = tag;
            if (tag.rightMeters > right.rightMeters) right = tag;
        }
        return recovery(now, stationarySince, left, right, camera);
    }

    private Recovery recovery(long now, long stationarySince, TagObservation first, TagObservation second,
                              AprilTagCorrection correction) {
        if (correction == null) return new Recovery(TagResult.DISABLED, null);
        if (first == null || second == null || first.id == second.id || first.captureNanos != second.captureNanos) {
            return new Recovery(TagResult.RECOVERY_NEEDS_PAIR, null);
        }
        long captured = first.captureNanos;
        if (captured > now) return new Recovery(TagResult.FUTURE, null);
        if (captured < now - correction.maxAgeNanos) return new Recovery(TagResult.STALE, null);
        if (captured < stationarySince) return new Recovery(TagResult.RECOVERY_MOVING, null);
        if (lastTagTime != null && captured <= lastTagTime) {
            return new Recovery(TagResult.REPEATED_OR_OUT_OF_ORDER, null);
        }
        if (!correction.validMeasurement(first) || !correction.validMeasurement(second)) {
            return new Recovery(TagResult.INVALID_MEASUREMENT, null);
        }
        GoalTag a = correction.trustedGoal(first);
        GoalTag b = correction.trustedGoal(second);
        if (a == null || b == null) return new Recovery(TagResult.UNTRUSTED_GOAL, null);
        if (!correction.plausibleMeasurement(first, a) || !correction.plausibleMeasurement(second, b)) {
            return new Recovery(TagResult.QUALITY_GATE, null);
        }
        Point2d zeroA = correction.robotPosition(first, a, 0);
        Point2d zeroB = correction.robotPosition(second, b, 0);
        double fieldX = b.fieldPosition.xMeters - a.fieldPosition.xMeters;
        double fieldY = b.fieldPosition.yMeters - a.fieldPosition.yMeters;
        double bodyX = fieldX - (zeroB.xMeters - zeroA.xMeters);
        double bodyY = fieldY - (zeroB.yMeters - zeroA.yMeters);
        double baseline = Math.hypot(fieldX, fieldY);
        // Conservative simulated recovery thresholds. A short or inconsistent pair provides no yaw.
        if (baseline < .10 || Math.abs(Math.hypot(bodyX, bodyY) - baseline) > .015) {
            return new Recovery(TagResult.RECOVERY_AMBIGUOUS, null);
        }
        double yaw = Math.atan2(fieldY, fieldX) - Math.atan2(bodyY, bodyX);
        Point2d fromA = correction.robotPosition(first, a, yaw);
        Point2d fromB = correction.robotPosition(second, b, yaw);
        return new Recovery(TagResult.RECOVERED, new Pose2d(new Point2d((fromA.xMeters + fromB.xMeters) / 2,
                (fromA.yMeters + fromB.yMeters) / 2), wrapped(yaw)));
    }

    private void acceptRecovery(Pose2d pose, long capture) {
        recoveredPose = pose;
        recoveredAt = capture;
    }

    private static double wrapped(double angle) {
        return Math.atan2(Math.sin(angle), Math.cos(angle));
    }

    public Long lastRecoveryTimeNanos() {
        return recoveredAt;
    }

    public void invalidateRecovery() {
        recoveredPose = null;
        recoveredAt = null;
    }

    private void updatePinpoint(long now, PinpointSample sample) {
        if (sample == null || sample.timeNanos > now
                || (pinpointPose != null && sample.timeNanos <= lastPinpointTime)
                || !Double.isFinite(sample.xMeters) || !Double.isFinite(sample.yMeters)
                || !Double.isFinite(sample.headingRadians)) {
            return;
        }
        Pose2d devicePose = new Pose2d(new Point2d(sample.xMeters, sample.yMeters), sample.headingRadians);
        if (recoveredPose != null && now - recoveredAt <= correction.maxAgeNanos) {
            fieldAnchor = recoveredPose;
            odometryRestarts++;
            fieldOffset = new Point2d(0, 0);
            history.clear();
            initialDevicePose = devicePose;
        } else if (initialDevicePose == null) {
            initialDevicePose = devicePose;
        }
        invalidateRecovery();
        pinpointPose = CoordinateTransform.robotToField(fieldAnchor,
                CoordinateTransform.fieldToRobot(initialDevicePose, devicePose));
        lastPinpointTime = sample.timeNanos;
        if (correction != null) {
            history.put(sample.timeNanos, pinpointPose);
            // Keep one sample before the vision window so we can bracket its first exposure.
            Long boundary = history.floorKey(now - correction.maxAgeNanos);
            if (boundary != null) {
                history.headMap(boundary, false).clear();
            }
        }
    }

    private TagResult applyTag(long now, TagObservation tag, AprilTagCorrection correction) {
        if (tag == null) return TagResult.NONE;
        if (correction == null) return TagResult.DISABLED;
        if (tag.captureNanos > now) return TagResult.FUTURE;
        if (tag.captureNanos < now - correction.maxAgeNanos) return TagResult.STALE;
        if (lastTagTime != null && tag.captureNanos <= lastTagTime) {
            return TagResult.REPEATED_OR_OUT_OF_ORDER;
        }
        lastTagTime = tag.captureNanos;

        Pose2d atCapture = pinpointAt(tag.captureNanos);
        if (atCapture == null || lastPinpointTime < now - correction.maxPinpointGapNanos) {
            return TagResult.NO_PINPOINT_HISTORY;
        }
        GoalTag goal = correction.trustedGoal(tag);
        if (goal == null) return TagResult.UNTRUSTED_GOAL;
        if (!correction.validMeasurement(tag)) return TagResult.INVALID_MEASUREMENT;
        if (!correction.plausibleMeasurement(tag, goal)) return TagResult.QUALITY_GATE;

        Point2d measured = correction.robotPosition(tag, goal, atCapture.headingRadians);
        Point2d predicted = withOffset(atCapture.position);
        return applyResidual(new Point2d(measured.xMeters - predicted.xMeters, measured.yMeters - predicted.yMeters), correction);
    }

    private TagResult applyResidual(Point2d residual, AprilTagCorrection correction) {
        double dx = residual.xMeters;
        double dy = residual.yMeters;
        if (Math.hypot(dx, dy) > correction.maxInnovationMeters) {
            boolean same = jump != null && Math.hypot(dx - jump.xMeters, dy - jump.yMeters) <= SAME_JUMP_METERS;
            jumpCount = same ? jumpCount + 1 : 1;
            jump = new Point2d(dx, dy);
            if (jumpCount < JUMPS_TO_ACCEPT) return TagResult.POSITION_JUMP;
            jump = null;
            fieldOffset = new Point2d(fieldOffset.xMeters + dx, fieldOffset.yMeters + dy);
            return TagResult.RELOCATED;
        }
        jump = null;

        fieldOffset = new Point2d(fieldOffset.xMeters + correction.gain * dx,
                fieldOffset.yMeters + correction.gain * dy);
        return TagResult.APPLIED;
    }

    private Pose2d pinpointAt(long time) {
        Map.Entry<Long, Pose2d> before = history.floorEntry(time);
        Map.Entry<Long, Pose2d> after = history.ceilingEntry(time);
        if (before == null || after == null) return null;
        if (before.getKey() == time) return before.getValue();
        long interval = after.getKey() - before.getKey();
        if (interval > correction.maxPinpointGapNanos) return null;
        double fraction = (time - before.getKey()) / (double) interval;
        Pose2d a = before.getValue();
        Pose2d b = after.getValue();
        double turn = CoordinateTransform.fieldToRobot(a, b).headingRadians;
        return new Pose2d(new Point2d(
                a.position.xMeters + fraction * (b.position.xMeters - a.position.xMeters),
                a.position.yMeters + fraction * (b.position.yMeters - a.position.yMeters)),
                a.headingRadians + fraction * turn);
    }

    private Point2d withOffset(Point2d position) {
        return new Point2d(position.xMeters + fieldOffset.xMeters, position.yMeters + fieldOffset.yMeters);
    }
}
