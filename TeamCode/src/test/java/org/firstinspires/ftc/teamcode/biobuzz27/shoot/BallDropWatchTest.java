package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.junit.Test;

public class BallDropWatchTest {
    private static final long MS = 1_000_000;
    private final BallDropWatch watch = new BallDropWatch(200, 150, 220 * MS, 200 * MS);

    private void at(long milliseconds, double rpm) {
        watch.update(milliseconds * MS, 5000, rpm);
    }

    private boolean waits(long milliseconds) {
        return watch.needsWait(milliseconds * MS);
    }

    @Test public void spinningUpIsNotABall() {
        for (int t = 0; t <= 400; t += 20) at(t, t * 10);
        assertFalse(waits(400));
        assertTrue(Double.isNaN(watch.lastDropRpm()));
    }

    @Test public void measuresTheDropAndTheRecovery() {
        at(0, 5000);
        at(20, 4600);
        at(40, 4100); // 測った回転数は少しずつ下がって見える
        at(60, 4500);
        assertFalse("次の球はまだ届かないので、給弾は止めない", waits(60));
        at(160, 4900);
        assertEquals(900, watch.lastDropRpm(), 0);
        assertEquals(.14, watch.lastRecoverySeconds(), 1e-9);
        assertFalse(waits(300));
    }

    @Test public void aSlowRecoveryWaitsButNeverLongerThanTheLimit() {
        at(0, 5000);
        at(20, 4100);
        for (int t = 40; t <= 600; t += 20) {
            at(t, 4300);
            assertEquals(t + " ms", t >= 240 && t < 440, waits(t));
        }
    }

    @Test public void aSecondBallBeforeTheRecoveryIsSeen() {
        at(0, 5000);
        at(20, 4100);
        at(300, 4700);
        at(320, 4000);
        assertFalse("次の球の後は、数え直す", waits(330));
        assertTrue(waits(560));
        at(700, 4900);
        assertEquals(700, watch.lastDropRpm(), 0);
    }

    @Test public void aNewTargetIsNotABall() {
        at(0, 5000);
        watch.update(20 * MS, 5600, 5000);
        assertFalse(waits(300));
        watch.update(320 * MS, 0, 5000);
        assertFalse(waits(330));
    }

    /** 電池が弱く、目標5000に対して4700までしか回らない時。 */
    @Test public void aWeakBatteryStillWaitsAfterABall() {
        for (int t = 0; t <= 940; t += 20) at(t, t * 5);
        at(960, 4700);
        assertFalse("回り始めは球ではない", waits(1200));
        at(980, 3900);
        assertFalse(waits(1000));
        at(1220, 4500);
        assertTrue("戻りきるまで待つ", waits(1220));
        at(1240, 4690);
        assertFalse("前に出ていた回転数の近くまで戻った", waits(1240));
        assertEquals(800, watch.lastDropRpm(), 0);
        at(1300, 3900);
        for (int t = 1320; t <= 1900; t += 20) {
            at(t, 4400);
            assertEquals("待つのは長くても0.2秒。" + t, t >= 1520 && t < 1720, waits(t));
        }
    }
}
