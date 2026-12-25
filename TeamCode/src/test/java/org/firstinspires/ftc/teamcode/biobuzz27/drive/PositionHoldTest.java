package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.PoseEstimator;
import org.junit.Test;

public class PositionHoldTest {
    private static final double STEP = .02;
    private final PositionHold hold = new PositionHold(4, .015, .8, .6, 4, Math.toRadians(1.5), 1.6);
    private long now = 1;
    private double x, y, heading, vx, vy, omega;

    /** 指令に0.1秒遅れで追いつく機体。 */
    private void step(boolean wanted, boolean measured, boolean aimTurning, double pushX, double pushTurn) {
        now += (long) (STEP * 1e9);
        hold.update(now, wanted, measured ? new Pose2d(new Point2d(x, y), heading) : null, 0, Math.hypot(vx, vy), omega, aimTurning);
        vx += (hold.x() - vx) * STEP / .1 + pushX * STEP;
        vy += (hold.y() - vy) * STEP / .1;
        omega += (hold.turn() - omega) * STEP / .1 + pushTurn * STEP;
        x += vx * STEP;
        y += vy * STEP;
        heading += omega * STEP;
    }

    private void run(double seconds, double pushX, double pushTurn) {
        for (double t = 0; t < seconds; t += STEP) step(true, true, false, pushX, pushTurn);
    }

    @Test public void comesBackAfterAPushWithoutSwinging() {
        run(.2, 0, 0);
        run(.3, 8, 5);
        assertTrue("押されて動いた " + x, x > .05 && heading > .05);
        double most = x, least = 9;
        for (int i = 0; i < 100; i++) {
            step(true, true, false, 0, 0);
            least = Math.min(least, x);
        }
        assertEquals(0, x, .02);
        assertEquals(0, heading, Math.toRadians(2));
        assertTrue("反対側へ行き過ぎない " + least, least > -.02);
        assertTrue(most > x);
    }

    @Test public void smallErrorsDoNotMoveTheRobot() {
        run(.1, 0, 0);
        x += .014;
        run(.02, 0, 0);
        assertEquals(0, hold.x(), 0);
        assertEquals(.014, hold.error(), 1e-9);
    }

    @Test public void takesTheNewPlaceAfterDriving() {
        run(.1, 0, 0);
        step(false, true, false, 0, 0); // スティックを動かした
        assertFalse(hold.active());
        x = 1;
        heading = 1;
        run(.1, 0, 0);
        assertEquals("元の場所へは戻らない", 0, hold.x(), 0);
        x += .1;
        run(.02, 0, 0);
        assertTrue(hold.x() < 0);
    }

    /** 走りながら押した時や、離した直後の惰性では、止まるまで目標を決めない。 */
    @Test public void waitsUntilTheRobotStops() {
        vx = .5;
        step(true, true, false, 0, 0);
        assertTrue(hold.active());
        run(1, 0, 0);
        assertEquals("行き過ぎた分を戻らない", 0, hold.x(), 0);
        assertTrue(x > .03);
    }

    @Test public void theAimTurnsTheRobotWhileThePlaceIsHeld() {
        run(.1, 0, 0);
        x += .1;
        heading += .5;
        step(true, true, true, 0, 0);
        assertEquals("向きは照準に任せる", 0, hold.turn(), 0);
        assertTrue("場所は戻る", hold.x() < 0);
        run(.5, 0, 0);
        assertEquals("回った後の向きを保つ", .5, heading, .05);
    }

    @Test public void withoutAPositionThereIsNoHold() {
        run(.1, 0, 0);
        x += .2;
        step(true, false, false, 0, 0);
        assertFalse(hold.active());
        assertEquals(0, hold.x(), 0);
        run(.02, 0, 0);
        assertEquals("戻った時は、今の場所から始める", 0, hold.x(), 0);
    }

    /** 位置を15.6 cm直した後、保持中にPinpointが0から数え直した。機体は動いていないので、指令も出ない。 */
    @Test public void aPinpointRestartDoesNotMoveTheRobot() {
        PoseEstimator position = new PoseEstimator(new Pose2d(new Point2d(-1, 1), 0));
        position.update(1, new PinpointSample(1, .64, 0, 0), null);
        assertTrue(position.touchWall(-1.156, Double.NaN, .2)); // タグでの補正と同じ所に入る
        for (int i = 2; i < 200; i++) {
            if (i == 100) position.resetTo(position.pose());
            position.update(i, new PinpointSample(i, i < 100 ? .64 : 0, 0, 0), null);
            hold.update(i * 20_000_000L, true, position.odometryPose(), position.odometryRestarts(), 0, 0, false);
            assertEquals("周 " + i, 0, Math.hypot(hold.x(), hold.y()), 0);
        }
        // 数え直した後も、押されれば戻る。
        position.update(200, new PinpointSample(200, .1, 0, 0), null);
        hold.update(200 * 20_000_000L, true, position.odometryPose(), position.odometryRestarts(), 0, 0, false);
        assertTrue(hold.x() < 0);
    }

    @Test public void aHugeJumpIsNotFollowed() {
        run(.1, 0, 0);
        x += .4; // 1周で飛んだ
        run(.1, 0, 0);
        assertEquals(0, hold.x(), 0);
        for (int i = 0; i < 40; i++) { // 少しずつ、0.6 mより遠くまで押された
            x += .02;
            step(true, true, false, 0, 0);
        }
        vx = 0;
        run(1, 0, 0);
        assertEquals(0, hold.x(), 0);
    }
}
