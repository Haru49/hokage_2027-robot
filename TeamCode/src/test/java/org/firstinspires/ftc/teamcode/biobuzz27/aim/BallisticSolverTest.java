package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import static java.lang.Math.toRadians;
import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.junit.Test;

public class BallisticSolverTest {
    private static final double SPEED = 5.6 / 5500, HEIGHT = 1.4965, DRAG = .47;
    private final BallisticSolver solver = solver(DRAG);

    private static BallisticSolver solver(double drag) {
        return new BallisticSolver(CoordinateTransform.fromSimFieldPose(0, 0, 0), 60, new BallisticSolver.Launcher(
                .058, .1919, -.059, .086, toRadians(77), SPEED, toRadians(26), 2500, 6000,
                new BallFlight(.071, .0249, drag, 1.2)), .08, .45);
    }

    /** Opening facing -X and down, like the raised end of a HIVE. */
    private final BallisticSolver.Opening opening = new BallisticSolver.Opening(new Point2d(0, 0), HEIGHT, -.87, 0, .5);

    private static Pose2d at(double x, double y, double degrees) {
        return new Pose2d(new Point2d(x, y), toRadians(degrees));
    }

    /** Independent flight integration in very small steps, with drag: closest distance to the opening center. */
    private static double miss(AimSolver.Solution shot, double distance) {
        double drag = 1.2 * DRAG * Math.PI * .0355 * .0355 / (2 * .0249);
        double h = shot.hoodRadians, x = .058 - .059 * Math.cos(h) + .086 * Math.sin(h);
        double z = .1919 + .059 * Math.sin(h) + .086 * Math.cos(h), best = 9, dt = 1e-5;
        double vx = shot.motorRpm * SPEED * Math.cos(toRadians(77) - h), vz = shot.motorRpm * SPEED * Math.sin(toRadians(77) - h);
        for (double t = 0; t < 2; t += dt) {
            best = Math.min(best, Math.hypot(x - distance, z - HEIGHT));
            x += vx * dt;
            z += vz * dt;
            double slowing = drag * Math.hypot(vx, vz);
            vx -= slowing * vx * dt;
            vz -= (9.80665 + slowing * vz) * dt;
        }
        return best;
    }

    @Test public void everyReachableDistancePassesThroughTheOpening() {
        for (double distance = .7; distance <= 1.7; distance += .1) {
            AimSolver.Solution shot = solver.solve(10, at(-distance, 0, 30), 0L, opening, 0, 0);
            assertEquals(AimSolver.Status.READY, shot.status);
            assertTrue("distance " + distance, shot.expectedToEnter);
            assertTrue(shot.hasShotSolution());
            assertTrue(shot.provisional);
            assertEquals(AimSolver.ShotReason.SOLUTION, shot.shotReason);
            assertEquals(distance, shot.distanceMeters, 1e-9);
            assertEquals(toRadians(-30), shot.bearingRadians, 1e-9);
            assertTrue(shot.motorRpm <= 6000 && shot.hoodRadians <= toRadians(26));
            assertTrue(miss(shot, distance) < .002);
        }
    }

    /** 抵抗0なら、前に使っていた放物線の式と、角度も回転数も同じになる。 */
    @Test public void withoutDragTheAnswerIsTheOldFormula() {
        BallisticSolver vacuum = solver(0);
        // 空気抵抗を入れる前のコード（5421dec）が出した答え: 距離[m]、フード[°]、rpm。
        double[][] old = {{.7, 3.5, 5003.7271}, {.9, 10.5, 5311.6556}, {1.1, 16, 5629.9161},
                {1.3, 21, 5997.9965}, {1.5, 22.5, 5947.7392}, {1.8, 24, 5973.6581}};
        for (double[] row : old) {
            AimSolver.Solution shot = vacuum.solve(10, at(-row[0], 0, 0), 0L, opening, 0, 0);
            assertEquals("distance " + row[0], row[1], Math.toDegrees(shot.hoodRadians), 1e-9);
            assertEquals("distance " + row[0], row[2], shot.motorRpm, 1e-3);
            double h = shot.hoodRadians, angle = toRadians(77) - h;
            double range = row[0] - (.058 - .059 * Math.cos(h) + .086 * Math.sin(h));
            double drop = range * Math.tan(angle) - (HEIGHT - (.1919 + .059 * Math.sin(h) + .086 * Math.cos(h)));
            assertEquals(Math.sqrt(9.80665 * range * range / (2 * drop)) / Math.cos(angle) / SPEED, shot.motorRpm, 1e-6);
        }
    }

    /** 走りながら（1 m/s、いろいろな向き）撃っても、別の計算で飛ばした球が口に入る。抵抗あり、なしの両方。 */
    @Test public void movingShotsStillEnter() {
        for (double drag : new double[] {0, DRAG}) {
            BallisticSolver moving = solver(drag);
            java.util.Random random = new java.util.Random(7);
            int entered = 0, wrong = 0;
            for (int i = 0; i < 400; i++) {
                double distance = .7 + .9 * random.nextDouble(), side = toRadians(100) * (random.nextDouble() - .5);
                double x = -distance * Math.cos(side), y = distance * Math.sin(side);
                double way = 2 * Math.PI * random.nextDouble(), vx = Math.cos(way), vy = Math.sin(way);
                AimSolver.Solution shot = moving.solve(10, at(x, y, 0), 0L, opening, vx, vy);
                boolean enters = movingMiss(shot, x, y, vx, vy, drag) < .08;
                if (enters) entered++;
                if (shot.hasShotSolution() && !enters) wrong++;
            }
            // 空気抵抗を入れる前のコードは、抵抗なしで約97%。
            assertTrue("drag " + drag + " entered " + entered, entered >= 380);
            assertTrue("drag " + drag + " wrong " + wrong, wrong <= 12);
        }
    }

    private static double movingMiss(AimSolver.Solution shot, double x, double y, double vx, double vy, double dragCoefficient) {
        double drag = 1.2 * dragCoefficient * Math.PI * .0355 * .0355 / (2 * .0249), dt = 2e-4, best = 9;
        double h = shot.hoodRadians, angle = toRadians(77) - h, speed = shot.motorRpm * SPEED, bearing = shot.bearingRadians;
        double forward = .058 - .059 * Math.cos(h) + .086 * Math.sin(h), z = .1919 + .059 * Math.sin(h) + .086 * Math.cos(h);
        x += forward * Math.cos(bearing);
        y += forward * Math.sin(bearing);
        vx += speed * Math.cos(angle) * Math.cos(bearing);
        vy += speed * Math.cos(angle) * Math.sin(bearing);
        double vz = speed * Math.sin(angle);
        for (double t = 0; t < 1.6; t += dt) {
            best = Math.min(best, Math.sqrt(x * x + y * y + (z - HEIGHT) * (z - HEIGHT)));
            double slowing = drag * Math.sqrt(vx * vx + vy * vy + vz * vz);
            x += vx * dt;
            y += vy * dt;
            z += vz * dt;
            vx -= slowing * vx * dt;
            vy -= slowing * vy * dt;
            vz -= (9.80665 + slowing * vz) * dt;
        }
        return best;
    }

    @Test public void dragNeedsAFasterWheelMostlyFromFarAway() {
        BallisticSolver vacuum = solver(0);
        double before = 0;
        for (double distance : new double[] {.8, 1.2, 1.6}) {
            // 同じくらいの角度で比べるため、どちらも一番遅くて済む角度を選ばせる。
            solver.preferBelow(3000);
            vacuum.preferBelow(3000);
            double extra = solver.solve(10, at(-distance, 0, 0), 0L, opening, 0, 0).motorRpm
                    - vacuum.solve(10, at(-distance, 0, 0), 0L, opening, 0, 0).motorRpm;
            assertTrue("distance " + distance + " extra " + extra, extra > before + 30 && extra < 400);
            before = extra;
        }
    }

    @Test public void aWeakBatteryNeverStopsAShot() {
        solver.preferBelow(5100); // 11 Vで余裕を持って保てる回転数
        AimSolver.Solution far = solver.solve(10, at(-1.5, 0, 0), 0L, opening, 0, 0);
        assertTrue(far.hasShotSolution() && far.motorRpm > 5100);
        assertTrue(miss(far, 1.5) < .002);
    }

    @Test public void aWeakBatteryChoosesASlowerShotButKeepsTheRange() {
        for (double distance : new double[] {1, 1.4, 1.8}) {
            solver.preferBelow(Double.POSITIVE_INFINITY);
            AimSolver.Solution before = solver.solve(10, at(-distance, 0, 0), 0L, opening, 0, 0);
            solver.preferBelow(5000);
            AimSolver.Solution weak = solver.solve(10, at(-distance, 0, 0), 0L, opening, 0, 0);
            assertTrue(before.hasShotSolution() && weak.hasShotSolution());
            assertTrue("distance " + distance, weak.motorRpm <= before.motorRpm);
            assertTrue(miss(weak, distance) < .002);
        }
    }

    @Test public void reasonsDistinguishDirectlyBelowCloseAndBeyondMotorRange() {
        AimSolver.Solution below = solver.solve(10, at(0, 0, 0), 0L, opening, 0, 0);
        assertEquals(AimSolver.ShotReason.DIRECTLY_BELOW, below.shotReason);
        assertTrue(Double.isNaN(below.bearingRadians));
        AimSolver.Solution close = solver.solve(10, at(-.10, 0, 0), 0L, opening, 0, 0);
        assertEquals(AimSolver.ShotReason.TOO_CLOSE, close.shotReason);
        AimSolver.Solution far = solver.solve(10, at(-4, 0, 0), 0L, opening, 0, 0);
        assertEquals(AimSolver.ShotReason.ABOVE_MAX_RPM, far.shotReason);
        assertFalse(far.hasShotSolution());
        assertEquals(0, far.bearingRadians, 1e-9);
    }

    @Test public void nearAxisHoodJoinsTheExistingCandidateAtTheBlendBoundary() {
        double boundary = BallisticSolver.NEAR_AXIS_BLEND_METERS;
        AimSolver.Solution inside = solver.solve(10, at(-boundary + 1e-6, 0, 0), 0L, opening, 0, 0);
        AimSolver.Solution outside = solver.solve(10, at(-boundary - 1e-6, 0, 0), 0L, opening, 0, 0);
        assertEquals(AimSolver.ShotReason.TOO_CLOSE, inside.shotReason);
        assertEquals(AimSolver.ShotReason.TOO_CLOSE, outside.shotReason);
        assertTrue(outside.hoodRadians > 0);
        assertEquals(outside.hoodRadians, inside.hoodRadians, toRadians(.01));
        assertEquals(outside.motorRpm, inside.motorRpm, 0);
    }

    @Test public void farAndRearPositionsStillAnswerButAreMarked() {
        for (Pose2d pose : new Pose2d[] {at(-4, 0, 0), at(1, 0, 0), at(0, 0, 0)}) {
            AimSolver.Solution shot = solver.solve(10, pose, 0L, opening, 0, 0);
            assertEquals(AimSolver.Status.READY, shot.status);
            assertFalse(shot.expectedToEnter);
            assertTrue(shot.motorRpm >= 2500 && shot.motorRpm <= 6000);
        }
    }

    @Test public void drivingSidewaysLeadsAgainstTheMotion() {
        AimSolver.Solution still = solver.solve(10, at(-1, 0, 0), 0L, opening, 0, 0);
        AimSolver.Solution moving = solver.solve(10, at(-1, 0, 0), 0L, opening, 0, .5);
        assertEquals(0, still.bearingRadians, 1e-9);
        assertTrue(moving.bearingRadians < toRadians(-10));
        assertEquals(1, moving.distanceMeters, 1e-9);
    }

    @Test public void oldPoseOrUnknownOpeningGivesNoAim() {
        assertEquals(AimSolver.Status.NO_FRESH_POSE, solver.solve(61, at(-1, 0, 0), 0L, opening, 0, 0).status);
        assertEquals(AimSolver.Status.NO_FRESH_POSE, solver.solve(10, at(-1, 0, 0), null, opening, 0, 0).status);
        assertEquals(AimSolver.Status.NO_TRUSTED_TARGET, solver.solve(10, at(-1, 0, 0), 0L, null, 0, 0).status);
    }
}
