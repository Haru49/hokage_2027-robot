package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.junit.Test;

public class RobotInputsTest {
    private static final long MS = 1_000_000;

    private static PinpointSample at(long milliseconds, double x) {
        return new PinpointSample(milliseconds * MS, x, 0, 0);
    }

    @Test public void oneWildPinpointValueIsDroppedAndASecondMeansTheDeviceRestarted() {
        PinpointFilter filter = new PinpointFilter();
        assertNotNull(filter.check(at(0, 1)));
        assertNotNull(filter.check(at(20, 1.04)));
        assertNull(filter.check(at(40, 3)));
        assertNotNull(filter.check(at(60, 1.1)));
        assertFalse(filter.restarted());
        assertNull(filter.check(null));
        assertNull(filter.check(at(80, 0)));
        assertNotNull(filter.check(at(100, .01)));
        assertTrue(filter.restarted());
        assertNotNull(filter.check(at(120, .02)));
        assertFalse(filter.restarted());
    }

    @Test public void velocityComesFromTheLastFewSamples() {
        RobotVelocity velocity = new RobotVelocity();
        assertEquals(0, velocity.x(), 0);
        for (int i = 0; i < 6; i++) velocity.add(i * 20 * MS,
                new Pose2d(new Point2d(i * .02, -i * .01), Math.PI - .01 + i * .02));
        assertEquals(1, velocity.x(), 1e-9);
        assertEquals(-.5, velocity.y(), 1e-9);
        assertEquals(1, velocity.turn(), 1e-9);
        velocity.clear();
        assertEquals(0, velocity.turn(), 0);
    }

    @Test public void hiveSideKeepsTheLastAnswerUntilTagsOrTheDriverChangeIt() {
        GoalTag high = new GoalTag(new Point2d(-.3, -.333), 1.265), low = new GoalTag(new Point2d(-.3, -.295), .902);
        HiveTagLayout tags = new HiveTagLayout(.13, .05, 200).add(34, high, low);
        HiveSide side = new HiveSide(0);
        side.see(tags);
        assertEquals(HiveSide.Source.ASSUMED, side.source());
        tags.trustedGoal(34, 100, .95);
        side.see(tags);
        assertEquals(0, side.end());
        tags.trustedGoal(34, 200, .93);
        side.see(tags);
        assertEquals(1, side.end());
        assertEquals(HiveSide.Source.TAG, side.source());
        tags.trustedGoal(34, 220, 1.08); // 傾いている途中
        side.see(tags);
        assertEquals(1, side.end());

        side.flipByDriver();
        tags.trustedGoal(34, 300, .91);
        tags.trustedGoal(34, 400, .91);
        side.see(tags);
        assertEquals(0, side.end());
        side.useTags();
        tags.trustedGoal(34, 500, .91);
        side.see(tags);
        assertEquals(1, side.end());

        side.assumeUnlessSeenSince(0, 450);
        assertEquals(1, side.end());
        side.assumeUnlessSeenSince(0, 600);
        assertEquals(0, side.end());
    }
}
