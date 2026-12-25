package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import static org.junit.Assert.*;

import org.junit.Test;

public class TagLookTest {
    private static final long MS = 1_000_000;
    private final TagLook look = new TagLook(0, Math.toRadians(150)); // 前と、左後ろ

    private static double rad(double degrees) {
        return Math.toRadians(degrees);
    }

    @Test public void aVisibleTagNeedsNoTurn() {
        look.update(0, true, true, true, rad(80));
        assertFalse(look.looking());
        look.update(20 * MS, true, false, false, rad(80));
        assertFalse("撃ち始めた後は、見えなくなっても回さない", look.looking());
    }

    @Test public void turnsTheShortWayToTheNearerCamera() {
        assertEquals(60, Math.toDegrees(look.turnToward(rad(60))), 1e-9);
        assertEquals("左100°のHIVEは後ろのカメラが近い", -50, Math.toDegrees(look.turnToward(rad(100))), 1e-9);
        assertEquals("右120°は、左へ回って後ろのカメラへ", 90, Math.toDegrees(look.turnToward(rad(-120))), 1e-9);
        look.update(0, true, false, false, rad(60));
        assertTrue(look.looking() && look.turnRate() > 0);
    }

    @Test public void stopsTurningWhenSeenAndFiresAfterTheCorrections() {
        look.update(0, true, false, false, rad(60));
        look.update(300 * MS, true, true, false, rad(40)); // 見えたが、まだ直っていない
        assertTrue(look.looking());
        assertEquals(0, look.turnRate(), 0);
        look.update(400 * MS, true, true, true, rad(40));
        look.update(880 * MS, true, true, true, rad(40));
        assertTrue(look.looking());
        look.update(900 * MS, true, true, true, rad(40));
        assertFalse(look.looking());
    }

    @Test public void theDriverAlwaysWinsAndReleasingStopsAtOnce() {
        look.update(0, true, false, false, rad(60));
        assertTrue(look.turnRate() != 0);
        look.update(20 * MS, false, false, false, rad(60));
        assertFalse(look.looking());
        assertEquals(0, look.turnRate(), 0);
    }

    @Test public void givesUpAfterAWhileSoThatTheShotIsNeverRefused() {
        look.update(0, true, false, false, rad(60));
        look.update(1999 * MS, true, false, false, rad(60));
        assertTrue(look.looking());
        look.update(2000 * MS, true, false, false, rad(60));
        assertFalse(look.looking());
        look.update(2100 * MS, true, false, false, rad(60));
        assertFalse(look.looking());
    }

    @Test public void waitsOnlyHalfASecondWhereATagShouldBeSeen() {
        look.update(0, true, false, false, rad(-175)); // 後ろのカメラの範囲の中
        assertTrue(look.looking());
        assertEquals("回しても変わらないので回さない", 0, look.turnRate(), 0);
        look.update(480 * MS, true, false, false, rad(-175));
        assertTrue(look.looking());
        look.update(500 * MS, true, false, false, rad(-175));
        assertFalse(look.looking());
    }

    @Test public void stopsWellInsideTheViewAndDoesNotTurnBack() {
        look.update(0, true, false, false, rad(60));
        look.update(300 * MS, true, false, false, rad(21));
        assertTrue(look.turnRate() > 0);
        look.update(320 * MS, true, false, false, rad(19));
        assertEquals(0, look.turnRate(), 0);
        look.update(340 * MS, true, false, false, rad(-50));
        assertEquals(0, look.turnRate(), 0);
    }

    @Test public void doesNothingWithoutAChassisCameraOrADirection() {
        TagLook none = new TagLook();
        none.update(0, true, false, false, rad(60));
        assertFalse(none.looking());
        look.update(0, true, false, false, Double.NaN);
        assertFalse(look.looking());
    }
}
