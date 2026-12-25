package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.junit.Test;

import static java.lang.Math.toRadians;
import static org.junit.Assert.*;

public class AimSolverTest {
    private static final Point2d TARGET = new Point2d(2, 0);

    private static Pose2d pose(double x, double y, double degrees) {
        return CoordinateTransform.fromSimFieldPose(x, y, degrees);
    }

    private static AimSolver solver(Pose2d mount) {
        return new AimSolver(mount, 60, 0, toRadians(26), 6000,
                new AimSolver.Sample(1, toRadians(2), 4200),
                new AimSolver.Sample(2, toRadians(8), 4800),
                new AimSolver.Sample(3, toRadians(20), 5500));
    }

    @Test
    public void fixedSetpointIsRobotRelativeAndUsesConfiguredBounds() {
        AimSolver aim=solver(pose(0, 0, 0));
        AimSolver.Solution fixed=aim.fixedInRobot(toRadians(-10), toRadians(14.49), 5500);
        assertEquals(AimSolver.Status.READY, fixed.status);
        assertEquals(toRadians(-10), fixed.bearingRadians, 1e-12);
        assertTrue(Double.isNaN(fixed.distanceMeters));
        assertEquals(AimSolver.Status.INVALID_GEOMETRY, aim.fixedInRobot(Double.NaN, 0, 5500).status);
        assertEquals(AimSolver.Status.INVALID_GEOMETRY, aim.fixedInRobot(0, toRadians(26.01), 5500).status);
        assertEquals(AimSolver.Status.READY, aim.fixedInRobot(0, toRadians(26), 6000).status);
        assertEquals(AimSolver.Status.INVALID_GEOMETRY, aim.fixedInRobot(0, 0, 6001).status);
    }

    @Test
    public void sameGoalFromSeveralHeadings() {
        AimSolver aim = solver(pose(0, 0, 0));
        for (int degrees : new int[] {0, 90, -90, 180, -143}) {
            AimSolver.Solution solution = aim.solve(60, pose(0, 0, degrees), 0L, TARGET);
            assertEquals(AimSolver.Status.READY, solution.status);
            assertEquals(toRadians(degrees == 180 ? 180 : -degrees), solution.bearingRadians, 1e-12);
            assertEquals(2, solution.distanceMeters, 1e-12);
        }
    }

    @Test
    public void mountOffsetRotatesWithRobotAndYawShiftsTheBearing() {
        AimSolver aim = solver(pose(.2, -.1, 15));
        AimSolver.Solution solution = aim.solve(60, pose(1, 1, 90), 0L, new Point2d(1.1, 2.7));
        assertEquals(AimSolver.Status.READY, solution.status);
        assertEquals(1.5, solution.distanceMeters, 1e-12);
        assertEquals(toRadians(-15), solution.bearingRadians, 1e-12);
        assertEquals(toRadians(5), solution.hoodRadians, 1e-12);
        assertEquals(4500, solution.motorRpm, 1e-12);
    }

    @Test
    public void interpolatesBothOutputsIncludingEndpointsAndRejectsExtrapolation() {
        AimSolver aim = solver(pose(0, 0, 0));
        double[][] samples = {{1, 2, 4200}, {2.5, 14, 5150}, {3, 20, 5500}};
        for (double[] sample : samples) {
            AimSolver.Solution result = aim.solve(0, pose(0, 0, 0), 0L, new Point2d(sample[0], 0));
            assertEquals(AimSolver.Status.READY, result.status);
            assertEquals(toRadians(sample[1]), result.hoodRadians, 1e-12);
            assertEquals(sample[2], result.motorRpm, 1e-12);
        }
        for (double distance : new double[] {.99, 3.01}) {
            AimSolver.Solution result = aim.solve(0, pose(0, 0, 0), 0L, new Point2d(distance, 0));
            assertEquals(AimSolver.Status.OUTSIDE_TABLE, result.status);
            assertTrue(Double.isNaN(result.motorRpm));
        }
    }

    @Test
    public void missingStaleFutureOrDegenerateInputsFailClosed() {
        AimSolver aim = solver(pose(0, 0, 0));
        Pose2d origin = pose(0, 0, 0);
        assertEquals(AimSolver.Status.NO_FRESH_POSE, aim.solve(0, null, 0L, TARGET).status);
        assertEquals(AimSolver.Status.NO_FRESH_POSE, aim.solve(0, origin, null, TARGET).status);
        assertEquals(AimSolver.Status.NO_FRESH_POSE, aim.solve(0, origin, 1L, TARGET).status);
        assertEquals(AimSolver.Status.NO_FRESH_POSE, aim.solve(61, origin, 0L, TARGET).status);
        assertEquals(AimSolver.Status.NO_TRUSTED_TARGET, aim.solve(0, origin, 0L, null).status);
        assertEquals(AimSolver.Status.INVALID_GEOMETRY, aim.solve(0, origin, 0L, origin.position).status);
        assertEquals(AimSolver.Status.INVALID_GEOMETRY, aim.solve(0, pose(-Double.MAX_VALUE, 0, 0),
                0L, new Point2d(Double.MAX_VALUE, 0)).status);
    }

    @Test(expected = IllegalArgumentException.class)
    public void rejectsUnorderedTable() {
        new AimSolver(pose(0, 0, 0), 60, 0, toRadians(26), 6000,
                new AimSolver.Sample(2, 0, 4500), new AimSolver.Sample(1, 0, 4500));
    }
}
