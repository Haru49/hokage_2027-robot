package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection;
import org.junit.Test;

/** カメラの取付が車体かタレットか。間違えると、タレットを回しただけで位置がずれる。 */
public class TagCameraTest {
    private static final AprilTagCorrection FRONT = new AprilTagCorrection(new Pose2d(new Point2d(.176, .001), 0),
            .191, Math.PI / 4, (id, time) -> null, 1, 1, 3, 1, .13, .2, .5);

    @Test public void bothCamerasAreOnTheChassisAsInTheCad() {
        assertFalse(RobotConstants.Camera.FRONT_ON_TURRET);
        assertFalse(RobotConstants.Camera.REAR_ON_TURRET);
    }

    @Test public void turningTheTurretDoesNotMoveAChassisCamera() {
        assertSame(FRONT, TagCamera.at(FRONT, false, Math.PI / 2));
        assertSame("タレットの正面が未設定でも使える", FRONT, TagCamera.at(FRONT, false, Double.NaN));
    }

    @Test public void aTurretCameraTurnsWithTheTurretAndNeedsItsAngle() {
        assertNotSame(FRONT, TagCamera.at(FRONT, true, Math.PI / 2));
        assertNull(TagCamera.at(FRONT, true, Double.NaN));
    }

    @Test public void aNewTurretFrontIsComparedWithTheLastOne() {
        assertEquals(0, Launcher.shiftDegrees(Double.NaN, 500), 0);
        // 5:1のギアボックス（5.23）と歯車24:125。1回転は762.7カウント。
        assertEquals(5, Launcher.shiftDegrees(100, 100 + 28 * 5.23 * 125 / 24 * 5 / 360), 1e-9);
    }
}
