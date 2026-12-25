package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertNull;

import java.util.Collections;
import org.junit.Test;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator.TagResult;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator.FusionSource;

public class PoseEstimatorTest {
    private static final double EPS = 1e-9;

    @Test public void twoTurretCamerasUseTheirOwnMountAnglesAndCaptureTimesAndCorrectOnce() {
        AprilTagCorrection front = mountedCamera(.2, 0, 0);
        AprilTagCorrection rear = mountedCamera(-.3, 0, 180);
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0), front);
        estimator.update(0, sample(0, 0, 0, 0), null);
        estimator.update(20, sample(20, .2, 0, 0), null);
        estimator.update(40, sample(40, .4, 0, 0), null);
        Point2d axis = new Point2d(.1, 0);
        TagObservation a = tag(10, 34, 0, 0, 1.6);
        // 後カメラが逆を向いているため、+180°で正面を向く。撮影間の移動量は0.2m。
        TagObservation b = tag(30, 34, 0, 0, 1.1);
        PoseEstimator.FusionResult result = estimator.observePair(40, Collections.singletonList(a),
                front.atTurretAngle(axis, 0), Collections.singletonList(b), rear.atTurretAngle(axis, Math.PI), .12);
        assertEquals(FusionSource.BOTH, result.source);
        assertEquals(TagResult.APPLIED, result.result);
        assertEquals(34, result.frontId);
        assertEquals(34, result.rearId);
        assertEquals(0, result.disagreementMeters, EPS);
        assertPose(estimator, .45, 0, 0);
        assertEquals(FusionSource.NONE, estimator.observePair(40, Collections.singletonList(a), front,
                Collections.singletonList(b), rear, .12).source);
        assertPose(estimator, .45, 0, 0);
    }

    @Test public void disagreeingValidCamerasHoldPositionAndSingleValidCameraCanStillCorrect() {
        AprilTagCorrection camera = mountedCamera(0, 0, 0);
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0), camera);
        estimator.update(0, sample(0, 0, 0, 0), null);
        estimator.update(20, sample(20, .2, 0, 0), null);
        PoseEstimator.FusionResult result = estimator.observePair(20, Collections.singletonList(tag(10, 34, 0, 0, 2)),
                camera, Collections.singletonList(tag(10, 34, 0, 0, 1.8)), camera, .12);
        assertEquals(TagResult.VALID, result.front);
        assertEquals(TagResult.VALID, result.rear);
        assertEquals(FusionSource.CONFLICT, result.source);
        assertPose(estimator, .2, 0, 0);

        result = estimator.observePair(20, Collections.singletonList(tag(20, 34, 0, 0, 1.7)),
                camera, Collections.singletonList(tag(20, 34, 0, 0, 1.7)), null, .12);
        assertEquals(FusionSource.FRONT, result.source);
        assertEquals(TagResult.NO_TURRET_ANGLE, result.rear);
        assertPose(estimator, .25, 0, 0);
    }

    private static AprilTagCorrection mountedCamera(double x, double y, double yaw) {
        return new AprilTagCorrection(pose(x, y, yaw), 1, 0,
                (id, time) -> id == 34 ? new GoalTag(new Point2d(2, 0), 1) : null,
                100, 40, 5, 2, .08, .4, .5);
    }

    @Test
    public void simultaneousTrustedPairRecoversWithoutPriorPoseAndReanchorsPinpointOnce() {
        AprilTagCorrection camera = new AprilTagCorrection(
                new Pose2d(new Point2d(0, 0), 0), 1, 0,
                (id, captured) -> id == 34 ? new AprilTagCorrection.GoalTag(new Point2d(2, -.15), 1)
                        : id == 36 ? new AprilTagCorrection.GoalTag(new Point2d(2, .15), 1) : null,
                120, 60, 2.5, 2, .08, .20, .75);
        PoseEstimator estimator = new PoseEstimator(new Pose2d(new Point2d(-.6, .7), .5), camera);
        TagObservation a = new TagObservation(20, 34, .15, 0, 1, .2);
        TagObservation b = new TagObservation(20, 36, -.15, 0, 1, .2);
        assertEquals(PoseEstimator.TagResult.RECOVERY_NEEDS_PAIR, estimator.recoverStationary(40, 0, a, null));
        assertEquals(PoseEstimator.TagResult.RECOVERY_MOVING, estimator.recoverStationary(40, 21, a, b));
        assertEquals(PoseEstimator.TagResult.RECOVERED, estimator.recoverStationary(40, 0, a, b));
        assertEquals(1, estimator.pose().position.xMeters, 1e-12);
        assertEquals(0, estimator.pose().position.yMeters, 1e-12);
        assertEquals(0, estimator.pose().headingRadians, 1e-12);
        assertNull(estimator.lastPinpointTimeNanos());
        assertEquals(PoseEstimator.TagResult.REPEATED_OR_OUT_OF_ORDER, estimator.recoverStationary(50, 0, a, b));
        estimator.update(60, new PinpointSample(60, 4, 5, 0), null);
        assertNull(estimator.lastRecoveryTimeNanos());
        assertEquals(1, estimator.pose().position.xMeters, 1e-12);
        assertEquals(0, estimator.pose().position.yMeters, 1e-12);
        estimator.update(80, new PinpointSample(80, 4.1, 5, 0), null);
        assertEquals(1.1, estimator.pose().position.xMeters, 1e-12);
        assertEquals("位置を取り直した時に1回だけ増える", 1, estimator.odometryRestarts());
    }

    @Test
    public void wallTouchCorrectsOnlyThatAxisAndIgnoresAFarWall() {
        PoseEstimator estimator = new PoseEstimator(pose(-1, 2, 90));
        assertEquals(false, estimator.touchWall(0, 0, .15));
        estimator.update(10, sample(10, 8, -3, 90), null);
        assertEquals(true, estimator.touchWall(Double.NaN, 2.1, .15));
        assertPose(estimator, -1, 2.1, 90);
        assertEquals(false, estimator.touchWall(-1.2, 2.1, .15));
        assertPose(estimator, -1, 2.1, 90);
        estimator.update(20, sample(20, 8.5, -3, 90), null);
        assertPose(estimator, -.5, 2.1, 90);
    }

    @Test
    public void knownPoseResetContinuesFromTheNextSample() {
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0));
        estimator.update(10, sample(10, 1, 1, 0), null);
        estimator.touchWall(.1, 0, .15);
        estimator.resetTo(pose(-1.6, -1.583, -90));
        assertPose(estimator, -1.6, -1.583, -90);
        estimator.update(20, sample(20, 2, 2, 0), null);
        assertPose(estimator, -1.6, -1.583, -90);
        estimator.update(30, sample(30, 2.1, 2, 0), null);
        assertPose(estimator, -1.6, -1.683, -90);
        assertEquals("壁での補正では増えず、置き直した時だけ増える", 1, estimator.odometryRestarts());
    }

    @Test
    public void alignsNonzeroDeviceOriginAndTracksTranslationAndTurn() {
        PoseEstimator estimator = new PoseEstimator(pose(-1, 2, 90));
        assertNull(estimator.lastPinpointTimeNanos());
        estimator.update(0, null, null);
        assertPose(estimator, -1, 2, 90);
        estimator.update(10, sample(10, 8, -3, 90), null);
        estimator.update(20, sample(20, 8, -2, 90), null);
        assertPose(estimator, -1, 3, 90);
        estimator.update(30, sample(30, 8, -2, 190), null);
        assertPose(estimator, -1, 3, -170);
    }

    @Test
    public void holdsThroughMissingInvalidAndRepeatedSamplesThenResumesFromCumulativePose() {
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0));
        estimator.update(0, sample(0, 0, 0, 0), null);
        estimator.update(10, sample(10, .2, 0, 0), null);
        estimator.update(20, null, null);
        estimator.update(30, sample(30, Double.NaN, 0, 0), null);
        estimator.update(40, sample(10, 20, 0, 0), null);
        estimator.update(50, sample(51, 20, 0, 0), null);
        assertPose(estimator, .2, 0, 0);
        assertEquals(Long.valueOf(10), estimator.lastPinpointTimeNanos());
        estimator.update(60, sample(60, .5, 0, 12), null);
        assertPose(estimator, .5, 0, 12);
    }

    @Test
    public void appliesDelayedTagAtCaptureAndCarriesCorrectionThroughLaterMotion() {
        PoseEstimator estimator = withCamera();
        estimator.update(0, sample(0, 0, 0, 0), null);
        // At t=10, the halfway odometry pose is x=.2, while the observed robot is x=.1.
        // Goal (2,0,1), lens (.2,.1,.2), yaw +90 deg and pitch +45 deg.
        estimator.update(20, sample(20, .4, 0, 0), tag(10, 34, 1.7, -.9 / Math.sqrt(2), .7 / Math.sqrt(2)));
        assertEquals(TagResult.APPLIED, estimator.lastTagResult());
        assertPose(estimator, .35, 0, 0);
        estimator.update(40, sample(40, .6, .2, 90), null);
        assertPose(estimator, .55, .2, 90);
    }

    @Test
    public void interpolatesHeadingAcrossTheSignedBoundary() {
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 179),
                new AprilTagCorrection(pose(0, 0, 0), .2, 0, (id, time) ->
                        new GoalTag(new Point2d(-2, 0), 1), 100, 40, 5, 2, .1, .4, 1));
        estimator.update(0, sample(0, 0, 0, 179), null);
        estimator.update(20, sample(20, 0, 0, -179), tag(10, 34, 0, -.8, 2));
        assertEquals(TagResult.APPLIED, estimator.lastTagResult());
        assertPose(estimator, 0, 0, -179);
    }

    @Test
    public void ignoresDuplicateOlderAndFutureFrames() {
        PoseEstimator estimator = withCamera();
        estimator.update(0, sample(0, 0, 0, 0), null);
        estimator.update(10, sample(10, 0, 0, 0), tag(11, 34, 1.7, -.9 / Math.sqrt(2), .7 / Math.sqrt(2)));
        assertEquals(TagResult.FUTURE, estimator.lastTagResult());
        TagObservation valid = tag(10, 34, 1.7, -.9 / Math.sqrt(2), .7 / Math.sqrt(2));
        estimator.update(20, sample(20, 0, 0, 0), valid);
        assertEquals(TagResult.APPLIED, estimator.lastTagResult());
        estimator.update(30, sample(30, 0, 0, 0), valid);
        assertEquals(TagResult.REPEATED_OR_OUT_OF_ORDER, estimator.lastTagResult());
        estimator.update(40, sample(40, 0, 0, 0), tag(9, 34, 0, 0, 1));
        assertEquals(TagResult.REPEATED_OR_OUT_OF_ORDER, estimator.lastTagResult());
        estimator.update(120, sample(120, 0, 0, 0), valid);
        assertEquals(TagResult.STALE, estimator.lastTagResult());
        assertPose(estimator, .05, 0, 0);
    }

    @Test
    public void rejectsUntrustedInvalidLowQualityAndJumpingObservationsWhileTracking() {
        PoseEstimator estimator = withCamera();
        estimator.update(0, sample(0, 0, 0, 0), null);
        assertRejected(estimator, 10, tag(10, 99, 0, 0, 1), TagResult.UNTRUSTED_GOAL);
        assertRejected(estimator, 20, tag(20, 34, Double.POSITIVE_INFINITY, 0, 1),
                TagResult.INVALID_MEASUREMENT);
        assertRejected(estimator, 30, tag(30, 34, 0, 0, -1), TagResult.INVALID_MEASUREMENT);
        assertRejected(estimator, 40, tag(40, 34, 0, 0, 1), TagResult.QUALITY_GATE);
        assertRejected(estimator, 50, tag(50, 34, 0, -.9 / Math.sqrt(2), .7 / Math.sqrt(2)),
                TagResult.POSITION_JUMP);
        assertRejected(estimator, 60, tag(60, 34, 1.7, -.9 / Math.sqrt(2), .7 / Math.sqrt(2)),
                TagResult.UNTRUSTED_GOAL);
    }

    @Test
    public void rejectsTagsWithoutFreshBracketingOdometry() {
        PoseEstimator estimator = withCamera();
        estimator.update(0, sample(0, 0, 0, 0), null);
        estimator.update(50, null, tag(0, 34, 0, 0, 1));
        assertEquals(TagResult.NO_PINPOINT_HISTORY, estimator.lastTagResult());
        estimator.update(60, sample(60, .3, 0, 0), tag(10, 34, 0, 0, 1));
        assertEquals(TagResult.NO_PINPOINT_HISTORY, estimator.lastTagResult());
        estimator.update(65, null, tag(61, 34, 0, 0, 1));
        assertEquals(TagResult.NO_PINPOINT_HISTORY, estimator.lastTagResult());
        assertPose(estimator, .3, 0, 0);
    }

    @Test
    public void visionIsDisabledWithoutAnExplicitPolicy() {
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0));
        estimator.update(0, sample(0, 0, 0, 0), tag(0, 34, 0, 0, 1));
        assertEquals(TagResult.DISABLED, estimator.lastTagResult());
        assertPose(estimator, 0, 0, 0);
    }

    private static PoseEstimator withCamera() {
        GoalTag goal = new GoalTag(new Point2d(2, 0), 1);
        return new PoseEstimator(pose(0, 0, 0), new AprilTagCorrection(pose(.2, .1, 90), .2,
                Math.PI / 4, (id, time) -> id == 34 && time < 60 ? goal : null,
                100, 40, 5, 2, .08, .4, .5));
    }

    private static void assertRejected(PoseEstimator estimator, long time, TagObservation tag,
            TagResult result) {
        double dx = time / 1000.0;
        estimator.update(time, sample(time, dx, 0, 0), tag);
        assertEquals(result, estimator.lastTagResult());
        assertPose(estimator, dx, 0, 0);
    }

    private static PinpointSample sample(long t, double x, double y, double yaw) {
        return new PinpointSample(t, x, y, Math.toRadians(yaw));
    }

    private static TagObservation tag(long t, int id, double right, double down, double depth) {
        return new TagObservation(t, id, right, down, depth, .2);
    }

    private static Pose2d pose(double x, double y, double yaw) {
        return new Pose2d(new Point2d(x, y), Math.toRadians(yaw));
    }

    private static void assertPose(PoseEstimator estimator, double x, double y, double yaw) {
        Pose2d observed = estimator.pose();
        assertEquals(x, observed.position.xMeters, EPS);
        assertEquals(y, observed.position.yMeters, EPS);
        assertEquals(yaw, Math.toDegrees(observed.headingRadians), EPS);
    }

    @Test
    public void repeatedEqualJumpsMoveTheEstimateButScatteredOnesDoNot() {
        GoalTag goal = new GoalTag(new Point2d(2, 0), 1);
        AprilTagCorrection camera = new AprilTagCorrection(pose(0, 0, 0), 1, 0, (id, time) -> goal,
                100, 40, 5, 2, .08, .2, .5);
        PoseEstimator estimator = new PoseEstimator(pose(0, 0, 0), camera);
        for (int i = 1; i <= 8; i++) { // The robot seems to be at x=0.5 and x=1.0 by turns.
            estimator.update(10 * i, sample(10 * i, 0, 0, 0), tag(10 * i, 34, 0, 0, i % 2 == 0 ? 1.5 : 1));
            assertEquals(TagResult.POSITION_JUMP, estimator.lastTagResult());
        }
        for (int i = 9; i <= 12; i++) {
            estimator.update(10 * i, sample(10 * i, 0, 0, 0), tag(10 * i, 34, 0, 0, 1.45));
        }
        assertEquals(TagResult.RELOCATED, estimator.lastTagResult());
        assertPose(estimator, .55, 0, 0);
        assertEquals(0, estimator.odometryPose().position.xMeters, 0);
    }
}
