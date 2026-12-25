package org.firstinspires.ftc.teamcode.biobuzz27.auto;

import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem.WheelSpeeds;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.junit.Test;

import static org.junit.Assert.*;

public class AutoCommandTest {
    private static final double RPM = 5500;
    private static final double FEED = 2000;
    private long now;
    private Long sampleTime = 0L;
    private Pose2d estimate = pose(0);
    private Point2d goal = new Point2d(2, 0);
    private String obstacle;
    private boolean released;
    private WheelSpeeds wheels;
    private Double hoodTarget;
    private double flywheel, intake, turretRate;

    private final DriveSubsystem drive = new DriveSubsystem(new RobotModel(.210, .276),
            2, .12, 60, () -> estimate, () -> sampleTime, () -> now, (p, s, t) -> obstacle,
            value -> wheels = value);
    private final Object encoderEpoch = new Object();
    private final TurretSubsystem.Config turretConfig = new TurretSubsystem.Config(
            -3.3, 3.3, 28, 25, 1, 3, 8, 10, .01);
    private final TurretSubsystem turret = new TurretSubsystem(TurretSubsystem.Reference.verified(turretConfig,
            new TurretSubsystem.EncoderSample(0,10,encoderEpoch), 700/(2*Math.PI),
            -3.5, 3.5, .1, 60, 250, 60), value -> turretRate = value);
    private final LauncherSubsystem launcher = new LauncherSubsystem(new LauncherSubsystem.Config(
            FEED, 200, .02, .052, .26, 10, 20), turret,
            new LauncherSubsystem.Output() {
                @Override public void feedMotorRpm(double rpm) { intake = rpm; }
                @Override public void shooterMotorRpm(double rpm) { flywheel = rpm; }
                @Override public void hoodRadians(Double target) { hoodTarget = target; }
            });
    private final AimSolver solver = new AimSolver(pose(0), 60, 0, .45, 6000,
            new AimSolver.Sample(.8, 0, RPM), new AimSolver.Sample(1.2, 0, RPM));

    private final AutoCommand command = new AutoCommand(new AutoCommand.Config(
            .35, 1.6, .009, .01, 4, 5, 60, 1000), drive, launcher,
            () -> now, () -> estimate, () -> sampleTime,
            time -> solver.solve(time, estimate, sampleTime, goal),
            () -> new LauncherSubsystem.Feedback(new TurretSubsystem.EncoderSample(now,10,encoderEpoch),
                    0, RPM, LauncherSubsystem.Ball.YELLOW),
            () -> released, pose(.5), pose(1));

    private static Pose2d pose(double x) {
        return new Pose2d(new Point2d(x, 0), 0);
    }

    private void tick(long time) {
        sampleTime = now = time;
        command.execute();
    }

    private void stopOutputs() {
        assertEquals(0, wheels.frontLeft, 0);
        assertEquals(0, wheels.frontRight, 0);
        assertEquals(0, wheels.rearLeft, 0);
        assertEquals(0, wheels.rearRight, 0);
        assertEquals(0, turretRate, 0);
        assertEquals(0, intake, 0);
        assertEquals(0, flywheel, 0);
        assertNull(hoodTarget);
    }

    private void arrive() {
        long start = now;
        command.initialize();
        estimate = pose(.5);
        tick(start + 10);
        estimate = pose(1);
        tick(start + 20);
        assertEquals(AutoCommand.State.SHOOTING, command.state());
        assertEquals(0, wheels.frontLeft, 0);
    }

    @Test public void onlyCompletesAfterBothWaypointsConfirmedExitAndDelayedStop() {
        command.initialize();
        stopOutputs();
        tick(0);
        assertTrue(wheels.frontLeft > 0);
        estimate = pose(.5);
        tick(5);
        assertEquals(0, wheels.frontLeft, 0);
        assertEquals(AutoCommand.State.DRIVING, command.state());
        estimate = pose(1);
        tick(10);
        assertEquals(AutoCommand.State.SHOOTING, command.state());
        assertEquals(RPM, flywheel, 1e-9);
        tick(20);
        assertEquals(FEED, intake, 0);
        released = true;
        tick(21);
        assertEquals(0, intake, 0);
        assertEquals(RPM, flywheel, 1e-9);
        tick(40);
        assertEquals(AutoCommand.State.STOP_DELAY, command.state());
        tick(41);
        assertEquals(AutoCommand.State.DONE, command.state());
        assertTrue(command.isFinished());
        stopOutputs();
    }

    @Test public void abortsOnPredictorBlockAndStalePose() {
        command.initialize();
        obstacle = "HIVE";
        tick(0);
        assertEquals(AutoCommand.State.BLOCKED, command.state());
        assertEquals("HIVE", command.driveStatus());
        stopOutputs();

        command.initialize();
        now = 61;
        command.execute();
        assertEquals(AutoCommand.State.NO_FRESH_POSE, command.state());
        stopOutputs();
    }

    @Test public void abortsOnOutOfTableOrTimeout() {
        goal = new Point2d(0, 2);
        command.initialize();
        estimate = pose(.5);
        tick(10);
        estimate = pose(1);
        tick(20);
        assertEquals(AutoCommand.State.NO_AIM, command.state());
        stopOutputs();

        command.initialize();
        tick(1020);
        assertEquals(AutoCommand.State.TIMEOUT, command.state());
        stopOutputs();
    }

    @Test public void rejectsPrematureReleaseAndCancelsAnActiveShot() {
        arrive();
        released = true;
        tick(21);
        assertEquals(AutoCommand.State.CONTROL_ERROR, command.state());
        stopOutputs();

        released = false;
        arrive();
        tick(now + 10);
        assertEquals(FEED, intake, 0);
        command.end(true);
        assertEquals(AutoCommand.State.CANCELLED, command.state());
        stopOutputs();
    }
}
