package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallFlight;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallisticSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveTagLayout;
import org.junit.Test;

public class FieldMapTest {
    /** シムの場のデータ（公式STEPから）: id, x, 開始時の y, 高さ, 傾いた後の y, 高さ。 */
    private static final double[][] TAGS = {
            {30, -.1585, .2949, .9022, .3329, 1.2646}, {33, -.4887, .2949, .9022, .3329, 1.2646},
            {34, -.4887, -.3329, 1.2646, -.2949, .9022}, {36, -.2538, -.3329, 1.2646, -.2949, .9022},
            {38, .1590, -.2949, .9022, -.3329, 1.2646}, {41, .4892, -.2949, .9022, -.3329, 1.2646},
            {42, .4892, .3329, 1.2646, .2949, .9022}, {45, .1590, .3329, 1.2646, .2949, .9022}};

    private final BallisticSolver solver = new BallisticSolver(
            new Pose2d(new Point2d(RobotConstants.Turret.AXIS_FORWARD_M, 0), 0), 1,
            new BallisticSolver.Launcher(.058, .1919, -.059, .086, Math.toRadians(77), 5.6 / 5500,
                    Math.toRadians(26), 2500, 6000,
                    new BallFlight(.071, .0249, .47, 1.2)), .08, .45);

    @Test public void tagsMatchTheFieldDataAtBothTilts() {
        for (double[] tag : TAGS) for (int end = 0; end < 2; end++) {
            HiveTagLayout layout = new FieldMap(tag[0] < 38 ? Alliance.RED : Alliance.BLUE).tagLayout();
            double height = tag[3 + 2 * end];
            assertNull(layout.trustedGoal((int) tag[0], 100, height));
            GoalTag goal = layout.trustedGoal((int) tag[0], 200, height);
            assertEquals(end, layout.confirmedEnd());
            assertEquals(tag[1], goal.fieldPosition.xMeters, .002);
            assertEquals(tag[2 + 2 * end], goal.fieldPosition.yMeters, .002);
            assertEquals(height, goal.heightMeters, .002);
        }
        assertNull(new FieldMap(Alliance.RED).tagLayout().trustedGoal(42, 100, .9));
    }

    @Test public void raisedCellIsNearTheSpectatorsForRedAtTheStart() {
        assertEquals("手前", new FieldMap(Alliance.RED).raisedSideName(0));
        assertEquals("奥", new FieldMap(Alliance.RED).raisedSideName(1));
        assertEquals("奥", new FieldMap(Alliance.BLUE).raisedSideName(0));
    }

    @Test public void bluePlanIsTheRedPlanTurnedAroundTheFieldCenter() {
        Pose2d red = new FieldMap(Alliance.RED).cornerPose(), blue = new FieldMap(Alliance.BLUE).cornerPose();
        assertEquals(-red.position.xMeters, blue.position.xMeters, 1e-12);
        assertEquals(-red.position.yMeters, blue.position.yMeters, 1e-12);
        assertEquals(Math.toRadians(90), blue.headingRadians, 1e-12);
    }

    @Test public void cellClearanceRejectsHitsButKeepsAimingAndNormalShots() {
        for (Alliance alliance : Alliance.values()) {
            FieldMap field = new FieldMap(alliance);
            for (double[] spot : new double[][] {{.5, 0}, {.6, 60}, {.8, 75}, {1.1, 90}}) {
                AimSolver.Solution blocked = shotAt(field, spot[0], spot[1], 0);
                assertEquals(AimSolver.ShotReason.CELL_CLEARANCE, blocked.shotReason);
                assertEquals(AimSolver.Status.READY, blocked.status);
                assertFalse(blocked.hasShotSolution());
                assertTrue(Double.isFinite(blocked.bearingRadians));
                assertTrue(blocked.motorRpm > 0);
            }
            for (int end = 0; end < 2; end++) {
                assertTrue(shotAt(field, .6, 0, end).hasShotSolution());
                assertTrue(shotAt(field, 1, 0, end).hasShotSolution());
                assertTrue(shotAt(field, 1.3, 45, end).hasShotSolution());
            }
        }
    }

    private AimSolver.Solution shotAt(FieldMap field, double distance, double approach, int end) {
        double radians = Math.toRadians(approach);
        double face = end == 0 ? 1 : -1;
        double fromAxis = distance + RobotConstants.Turret.AXIS_FORWARD_M;
        Pose2d pose = field.pose(-.324 + fromAxis * Math.sin(radians),
                face * (-.3685 - fromAxis * Math.cos(radians)), face * (90 + approach));
        return solver.solve(0, pose, 0L, field.opening(end), 0, 0);
    }
}
