package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.junit.Test;

import static org.junit.Assert.*;

public class VerifiedRegionsTest {
    private static final Point2d GOAL = new Point2d(0, 0);
    private static final Pose2d MOUNT = new Pose2d(GOAL, 0);

    private AimSolver map(AimSolver.Region... regions) {
        return AimSolver.withRegions(MOUNT, 60, 0, .5, 6000, regions);
    }

    private AimSolver.Solution solve(AimSolver solver, double x, double y, double yaw) {
        return solver.solve(20, new Pose2d(new Point2d(x, y), yaw), 20L, GOAL);
    }

    @Test public void choosesFieldSectorIndependentlyOfChassisHeading() {
        AimSolver solver = map(new AimSolver.Region(1, 2, -.5, .5, .12, 5500),
                new AimSolver.Region(1, 2, .5, 2, .22, 5700));
        assertEquals(5500, solve(solver, -1.25, 0, 0).motorRpm, 0);
        AimSolver.Solution turned = solve(solver, -1.25, 0, Math.PI/2);
        assertEquals(5500, turned.motorRpm, 0);
        assertEquals(-Math.PI/2, turned.bearingRadians, 1e-12);
        assertEquals(5700, solve(solver, 0, -1.25, 0).motorRpm, 0);
    }

    @Test public void holesAndStrictBoundariesCannotYieldMotorTargets() {
        AimSolver solver = map(new AimSolver.Region(1, 2, -.5, .5, .12, 5500),
                new AimSolver.Region(2.2, 2.5, -.5, .5, .22, 5700));
        assertEquals(AimSolver.Status.READY, solve(solver, -1, 0, 0).status);
        for (double x : new double[]{-.999, -2, -2.1, -2.5}) {
            AimSolver.Solution blocked = solve(solver, x, 0, 0);
            assertEquals(AimSolver.Status.UNVERIFIED_REGION, blocked.status);
            assertTrue(Double.isNaN(blocked.motorRpm));
        }
        assertEquals(AimSolver.Status.UNVERIFIED_REGION, solve(solver, 0, -1.5, 0).status);
        assertEquals(AimSolver.Status.UNVERIFIED_REGION, solve(map(), -1.5, 0, 0).status);
    }

    @Test public void handlesAzimuthSeamWithoutJoiningAnUnverifiedSector() {
        AimSolver negative = map(new AimSolver.Region(1, 2, -Math.PI, -3, .11, 5500));
        assertEquals(AimSolver.Status.READY, solve(negative, 1.5, 0, 0).status);
        assertEquals(AimSolver.Status.READY, solve(negative, 1.5, .01, 0).status);
        assertEquals(AimSolver.Status.UNVERIFIED_REGION, solve(negative, 1.5, -.01, 0).status);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsConflictingOverlaps() {
        map(new AimSolver.Region(1, 2, -.5, .5, .12, 5500),
                new AimSolver.Region(1.9, 2.5, 0, .8, .22, 5700));
    }
}
