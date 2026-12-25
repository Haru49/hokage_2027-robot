package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.localization.PositionSearch.State;
import org.junit.Test;

public class PositionSearchTest {
    private static final long MS = 1_000_000, NEVER = Long.MIN_VALUE;
    private final PositionSearch search = new PositionSearch();
    private long now = 1000 * MS;
    private double heading;

    /** 1周20 ms。回せと言われたら、その速さで回る。 */
    private void run(int cycles, boolean measured, boolean known, boolean visible, long correctedAt, double turnToView) {
        for (int i = 0; i < cycles; i++) {
            now += 20 * MS;
            heading += search.turnRate() * .02;
            search.update(now, measured, known, visible, correctedAt == 0 ? now : correctedAt, heading, turnToView);
        }
    }

    @Test public void shortGapsAndStandingStillNeedNoSearch() {
        run(10, true, false, false, NEVER, 1);
        assertEquals(State.OFF, search.state());
        run(10, false, true, false, NEVER, 1); // 途切れたが、動いていないので場所は分かっている
        assertEquals(State.OFF, search.state());
    }

    @Test public void stopsThenTurnsSlowlyToTheNearerSideUntilTheTagCorrectsThePosition() {
        run(10, false, false, false, NEVER, -1);
        assertTrue(search.active());
        assertEquals("まず止まる", 0, search.turnRate(), 0);
        run(20, false, false, false, NEVER, -1);
        assertEquals("近い方へ回る", -PositionSearch.TURN, search.turnRate(), 1e-9);
        run(10, false, false, true, 0, -1); // 見えて、直り始めた
        assertEquals(0, search.turnRate(), 0);
        assertEquals(State.SEARCHING, search.state());
        run(20, false, true, true, 0, -1); // 直っている間は、場所が分かっている
        assertEquals("Pinpointが戻るのを、少しだけ待つ", State.SEARCHING, search.state());
        run(80, false, true, true, 0, -1);
        assertEquals(State.FOUND, search.state());
        assertFalse(search.active());
    }

    @Test public void continuesAtOnceWhenThePinpointComesBack() {
        run(50, false, false, false, NEVER, 1);
        assertTrue(search.active());
        run(1, true, false, false, NEVER, 1);
        assertEquals(State.OFF, search.state());
        assertEquals(0, search.turnRate(), 0);
    }

    @Test public void staysStoppedAfterOneTurnWithoutATag() {
        run(600, false, false, false, NEVER, 1);
        assertEquals(State.FAILED, search.state());
        assertTrue(search.active());
        assertEquals(0, search.turnRate(), 0);
        assertTrue(search.turnedRadians() >= 2 * Math.PI && search.turnedRadians() < 2 * Math.PI + .1);
        assertTrue(search.seconds() < 10);
    }

    @Test public void aTagThatNeverCorrectsDoesNotHoldTheSearchForever() {
        run(45, false, false, true, NEVER, 1);
        assertEquals(0, search.turnRate(), 0);
        run(20, false, false, true, NEVER, 1);
        assertTrue(search.turnRate() != 0);
    }

    @Test public void pullsStraightBackOnceWhenItCannotTurn() {
        double most = 0;
        for (int i = 0; i < 150; i++) {
            now += 20 * MS;
            search.update(now, false, false, false, NEVER, 0, 1); // 向きが変わらない
            most = Math.min(most, search.forward());
            if (search.forward() != 0) assertEquals("下がる間は回らない", 0, search.turnRate(), 0);
        }
        assertEquals(-.25, most, 0);
        assertEquals("下がるのは1回だけ", 0, search.forward(), 0);
        assertTrue(search.turnRate() != 0);
    }

    @Test public void withoutAnyHeadingItMayShootButNotDrive() {
        for (int i = 0; i < 200 && search.state() != State.FOUND; i++) {
            now += 20 * MS;
            search.update(now, false, false, true, now, Double.NaN, Double.NaN);
        }
        assertEquals(State.FOUND, search.state());
        search.update(now += 20 * MS, false, true, true, now, Double.NaN, Double.NaN); // その場で撃つ間
        assertEquals(State.FOUND, search.state());
        search.update(now += 20 * MS, false, false, true, now, Double.NaN, Double.NaN); // 走る段階になった
        assertEquals(State.FAILED, search.state());
    }
}
