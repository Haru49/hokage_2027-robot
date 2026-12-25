package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.junit.Test;

public class HiveTagLayoutTest {
    private final GoalTag high = new GoalTag(new Point2d(-.3, -.333), 1.265);
    private final GoalTag low = new GoalTag(new Point2d(-.3, -.295), .902);
    private final HiveTagLayout layout = new HiveTagLayout(.04, .01, 200).add(34, high, low).add(36, high, low);

    @Test public void twoSteadyPicturesSelectTheEndAndATipSwitchesIt() {
        assertNull(layout.trustedGoal(34, 100, 1.26));
        assertEquals(-1, layout.confirmedEnd());
        assertSame(high, layout.trustedGoal(34, 200, 1.262));
        assertEquals(0, layout.confirmedEnd());
        long time = 300;
        for (double swinging : new double[] {1.18, 1.05, .96}) {
            assertNull(layout.trustedGoal(34, time += 20, swinging));
            assertEquals(-1, layout.confirmedEnd());
        }
        assertNull(layout.trustedGoal(34, 400, .905));
        assertSame(low, layout.trustedGoal(34, 500, .903));
        assertEquals(1, layout.confirmedEnd());
    }

    @Test public void movingThroughAnEndHeightOrALongGapIsNotSteady() {
        layout.trustedGoal(34, 100, .935);
        assertNull(layout.trustedGoal(34, 200, .915));
        assertNull(layout.trustedGoal(34, 401, .915));
        assertSame(low, layout.trustedGoal(34, 500, .915));
    }

    @Test public void aPairInOnePictureNeedsAnEarlierPicture() {
        assertNull(layout.trustedGoal(34, 100, 1.265));
        assertNull(layout.trustedGoal(36, 100, 1.265));
        assertSame(high, layout.trustedGoal(34, 200, 1.265));
        assertSame(high, layout.trustedGoal(36, 200, 1.265));
    }

    @Test public void unknownIdMissingHeightAndUselessHeightsAreRefused() {
        assertNull(layout.trustedGoal(42, 100, 1.265));
        assertNull(layout.trustedGoal(34, 100));
        assertThrows(IllegalArgumentException.class, () -> new HiveTagLayout(.04, .01, 200).add(1, high, high));
    }

    @Test public void tagsOnOppositeSidesConfirmTheSameTilt() {
        HiveTagLayout both = new HiveTagLayout(.13, .04, 200).add(34, high, low).add(30, low, high);
        both.trustedGoal(34, 100, 1.33);
        assertEquals(-1, both.confirmedEnd());
        both.trustedGoal(30, 200, .95);
        assertEquals(0, both.confirmedEnd());
        both.trustedGoal(30, 300, 1.25);
        both.trustedGoal(34, 400, .88);
        assertEquals(1, both.confirmedEnd());
    }
}
