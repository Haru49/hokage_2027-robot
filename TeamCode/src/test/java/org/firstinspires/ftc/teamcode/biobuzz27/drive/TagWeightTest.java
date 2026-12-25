package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import static org.junit.Assert.assertEquals;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.TagObservation;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator.TagResult;

public class TagWeightTest {
    @Test
    public void acceptedResidualScalesInBothAxesAndUntrustedExposureKeepsTheOffset() {
        check(.25, .03, -.02);
        check(.75, .09, -.06);
        check(1, .12, -.08);
    }

    private void check(double fraction, double expectedX, double expectedY) {
        Pose2d zero = new Pose2d(new Point2d(0, 0), 0);
        GoalTag goal = new GoalTag(new Point2d(1, 0), 1);
        AprilTagCorrection policy = new AprilTagCorrection(zero, 1, 0,
                (id, capture) -> id == 34 && capture == 20 ? goal : null,
                120, 60, 2.5, 2, .08, .20, fraction);
        PoseEstimator tracker = new PoseEstimator(zero, policy);
        tracker.update(0, new PinpointSample(0, 0, 0, 0), null);
        tracker.update(20, new PinpointSample(20, 0, 0, 0),
                new TagObservation(20, 34, -.08, 0, .88, .1));
        assertEquals(TagResult.APPLIED, tracker.lastTagResult());
        assertPose(tracker, expectedX, expectedY);
        tracker.update(40, new PinpointSample(40, .1, 0, 0),
                new TagObservation(40, 34, -.08, 0, .88, .1));
        assertEquals(TagResult.UNTRUSTED_GOAL, tracker.lastTagResult());
        assertPose(tracker, .1 + expectedX, expectedY);
    }

    private void assertPose(PoseEstimator tracker, double x, double y) {
        assertEquals(x, tracker.pose().position.xMeters, 1e-12);
        assertEquals(y, tracker.pose().position.yMeters, 1e-12);
        assertEquals(0, tracker.pose().headingRadians, 0);
    }
}
