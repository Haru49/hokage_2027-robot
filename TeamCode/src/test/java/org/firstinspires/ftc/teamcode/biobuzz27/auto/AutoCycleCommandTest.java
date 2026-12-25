package org.firstinspires.ftc.teamcode.biobuzz27.auto;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Result;
import org.firstinspires.ftc.teamcode.biobuzz27.auto.AutoCycleCommand.Step;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.junit.Test;

public class AutoCycleCommandTest {
    private static final long MS = 1_000_000;
    private long now;
    private Pose2d pose = at(0);
    private int held = 4;
    private boolean armUp, intake;
    private double feed, shooter, wallX = 99, wallY = 99;
    private DriveSubsystem.WheelSpeeds wheels;
    private final Object epoch = new Object();
    private final DriveSubsystem drive = new DriveSubsystem(new RobotModel(.210, .276), 2, .12, 60 * MS,
            () -> pose, () -> now, () -> now, (p, s, t) -> null, value -> wheels = value);
    private final TurretSubsystem.Config turretConfig = new TurretSubsystem.Config(-3.3, 3.3, 28, 25, 1, 3, 8, 10, .01);
    private final TurretSubsystem turret = new TurretSubsystem(TurretSubsystem.Reference.verified(turretConfig,
            new TurretSubsystem.EncoderSample(0, 10, epoch), 700 / (2 * Math.PI), -3.5, 3.5, .1, 60 * MS, 250 * MS, 60 * MS), value -> { });
    private final LauncherSubsystem launcher = new LauncherSubsystem(new LauncherSubsystem.Config(
            2000, 200, .02, .052, .26, 0, 0), turret, new LauncherSubsystem.Output() {
                @Override public void feedMotorRpm(double rpm) { feed = rpm; }
                @Override public void shooterMotorRpm(double rpm) { shooter = rpm; }
                @Override public void hoodRadians(Double target) { }
            });
    private final AimSolver aim = new AimSolver(at(0), 60 * MS, 0, .45, 6000, new AimSolver.Sample(.8, 0, 5000), new AimSolver.Sample(9, 0, 5000));

    private static Pose2d at(double x) { return new Pose2d(new Point2d(x, 0), 0); }

    private AutoCycleCommand cycle(Step... steps) {
        AutoCycleCommand command = new AutoCycleCommand(new AutoCycleCommand.Config(3, .02, .03, 4, 5, 4), drive, launcher,
                (up, on) -> { armUp = up; intake = on; }, () -> now, () -> pose,
                time -> aim.solve(time, pose, time, new Point2d(pose.position.xMeters + 1, 0)),
                () -> new LauncherSubsystem.Feedback(new TurretSubsystem.EncoderSample(now, 10, epoch), 0, 5000, LauncherSubsystem.Ball.YELLOW),
                () -> held, (x, y) -> { wallX = x; wallY = y; }, steps);
        command.initialize();
        return command;
    }

    private void tick(AutoCycleCommand command) { now += 20 * MS; command.execute(); }

    private boolean stopped() {
        return wheels.frontLeft == 0 && wheels.frontRight == 0 && wheels.rearLeft == 0 && wheels.rearRight == 0;
    }

    @Test public void shootsDrivesCollectsAndUsesTheChosenArm() {
        AutoCycleCommand command = cycle(Step.shoot("shoot", true, 5), Step.drive("go", at(1), 1, false, 5),
                Step.collect("take", at(2), .5, false, 5));
        tick(command);
        assertEquals(2000, feed, 0);
        assertTrue(armUp && stopped());
        held = 0;
        tick(command);
        assertEquals(0, feed, 0);
        assertEquals(0, shooter, 0);
        assertEquals(Result.DONE, command.step(0).result());
        tick(command);
        assertFalse(armUp || intake || stopped());
        pose = at(.99);
        tick(command);
        assertEquals(Result.DONE, command.step(1).result());
        tick(command);
        assertTrue(intake);
        held = 4;
        tick(command);
        assertFalse(intake);
        assertTrue(command.isFinished() && stopped());
    }

    @Test public void aBlockedStepIsSkippedWithItsReasonAndTheNextOneRuns() {
        AutoCycleCommand command = cycle(Step.drive("far", at(1), 1, true, .1), Step.drive("here", at(0), 1, true, 1));
        for (int i = 0; i < 5; i++) tick(command);
        assertEquals(Result.SKIPPED, command.step(0).result());
        assertEquals("TIME_LIMIT", command.step(0).reason());
        assertTrue(stopped());
        tick(command);
        assertTrue(command.isFinished());
        assertEquals(Result.DONE, command.step(1).result());
    }

    @Test public void pauseStopsOutputsAndFreezesTheLimit() {
        AutoCycleCommand command = cycle(Step.drive("go", at(1), 1, true, .1));
        tick(command);
        command.setPaused(true);
        for (int i = 0; i < 100; i++) tick(command);
        assertTrue(stopped());
        assertEquals(.02, command.elapsedSeconds(), 1e-9);
        command.setPaused(false);
        tick(command);
        assertFalse(stopped());
        assertEquals(Result.RUNNING, command.step(0).result());
    }

    @Test public void onlyAPressedWallReportsItsPosition() {
        held = 0;
        AutoCycleCommand command = cycle(Step.collect("wall", at(1), .5, true, 5).againstWall(.97, Double.NaN));
        pose = at(.5);
        for (int i = 0; i < 10; i++) tick(command);
        assertEquals(99, wallX, 0);
        for (int i = 0; i < 10; i++) tick(command);
        assertEquals("PRESSED", command.step(0).reason());
        assertEquals(.97, wallX, 0);
        assertTrue(Double.isNaN(wallY));
    }

    @Test public void lostOdometryAtAWallIsNotAPress() {
        held = 0;
        boolean[] updated = {false};
        AutoCycleCommand command = cycle(Step.collect("wall", at(1), .5, true, 5).againstWall(.97, Double.NaN))
                .withPoseCheck(() -> updated[0]);
        pose = at(.5);
        for (int i = 0; i < 60; i++) tick(command);
        assertEquals(Result.RUNNING, command.step(0).result());
        assertEquals(99, wallX, 0);
        updated[0] = true;
        for (int i = 0; i < 20; i++) tick(command);
        assertEquals("PRESSED", command.step(0).reason());
        assertEquals(.97, wallX, 0);
    }

    @Test public void theWheelSpinsDuringTheDriveAndKeepsSpinningIntoTheShot() {
        AutoCycleCommand command = cycle(Step.drive("go", at(1), 1, true, 5), Step.shoot("shoot", true, 5)).preparingShots();
        tick(command);
        assertEquals(5000, shooter, 0);
        assertEquals(0, feed, 0);
        assertFalse(stopped());
        pose = at(.99);
        tick(command);
        assertEquals(Result.DONE, command.step(0).result());
        assertEquals(5000, shooter, 0);
        assertTrue(stopped());
        tick(command);
        assertEquals(2000, feed, 0);
    }

    /** 車輪の速さから機体を動かす。向きは0のまま。 */
    private void roll(AutoCycleCommand command, int cycles) {
        for (int i = 0; i < cycles && !command.isFinished(); i++) {
            tick(command);
            double forward = (wheels.frontLeft + wheels.frontRight) / 2, left = (wheels.frontRight - wheels.frontLeft) / 2;
            pose = new Pose2d(new Point2d(pose.position.xMeters + forward * .02, pose.position.yMeters + left * .02), 0);
        }
    }

    private static Pose2d at(double x, double y) { return new Pose2d(new Point2d(x, y), 0); }

    @Test public void aPathPassesItsPointsWithoutStoppingAndSpeedsUpGradually() {
        AutoCycleCommand command = new AutoCycleCommand(new AutoCycleCommand.Config(3, .02, .03, 4, 5, 4).accelerating(3, 10),
                drive, launcher, (up, on) -> { }, () -> now, () -> pose, time -> null, () -> null, () -> held,
                (x, y) -> { }, Step.path("path", 1.5, true, 5, at(.6, 0), at(1, .5), at(1, 1.2)));
        command.initialize();
        double last = 0, slowest = 9, nearest = 9;
        for (int i = 0; i < 200 && !command.isFinished(); i++) {
            roll(command, 1);
            double speed = Math.hypot(wheels.frontLeft + wheels.frontRight, wheels.frontRight - wheels.frontLeft) / 2;
            if (!command.isFinished()) assertTrue("加速 " + (speed - last), speed - last <= .06 + 1e-9);
            last = speed;
            nearest = Math.min(nearest, Math.hypot(pose.position.xMeters - 1, pose.position.yMeters - .5));
            if (i > 20 && pose.position.yMeters < 1) slowest = Math.min(slowest, speed);
        }
        assertEquals(Result.DONE, command.step(0).result());
        assertEquals(1.2, pose.position.yMeters, .021);
        assertTrue("曲線から " + nearest, nearest < .06);
        assertTrue("途中で " + slowest, slowest > .7);
        assertTrue(command.elapsedSeconds() < 2.2);
    }

    @Test public void aRollingStepHandsItsSpeedToTheNextOne() {
        AutoCycleCommand command = cycle(Step.path("go", 1, true, 5, at(1)).rollingInto(.4), Step.collect("take", at(2), .4, true, 9));
        held = 0;
        while (command.stepIndex() == 0) roll(command, 1);
        assertFalse(stopped());
        assertEquals(.94, pose.position.xMeters, .03); // 終点の8 cm手前。経路の点の間隔（約4 cm）の分だけ遅れることがある
    }

    @Test public void aBlockedPathBacksOffTriesAgainAndThenGivesUp() {
        AutoCycleCommand command = cycle(Step.path("go", 1, true, 3, at(1)), Step.shoot("shoot", true, 5));
        boolean backwards = false;
        int cycles = 0;
        for (; command.stepIndex() == 0; cycles++) {
            tick(command); // 動けないので pose は変わらない
            backwards |= wheels.frontLeft < 0;
        }
        assertTrue(backwards);
        assertEquals(Result.SKIPPED, command.step(0).result());
        assertEquals("STUCK", command.step(0).reason());
        assertEquals(150, cycles, 1);
    }

    @Test public void aRestartedPathDoesNotReturnToPointsAlreadyPassed() {
        pose = at(.7);
        AutoCycleCommand command = cycle(Step.path("go", 1, true, 5, at(.3), at(1), at(2)));
        for (int i = 0; i < 20; i++) {
            roll(command, 1);
            assertTrue(wheels.frontLeft >= 0);
        }
    }

    @Test public void withoutAShotItMovesOnAndDoesNotCollectOnTopOfTheBalls() {
        AutoCycleCommand command = new AutoCycleCommand(new AutoCycleCommand.Config(3, .02, .03, 4, 5, 4), drive, launcher,
                (up, on) -> { armUp = up; intake = on; }, () -> now, () -> pose,
                time -> aim.solve(time, pose, time, new Point2d(pose.position.xMeters + 20, 0)), // 遠すぎて届かない
                () -> new LauncherSubsystem.Feedback(new TurretSubsystem.EncoderSample(now, 10, epoch), 0, 5000, LauncherSubsystem.Ball.YELLOW),
                () -> held, (x, y) -> { }, Step.shoot("shoot", true, 5), Step.collect("take", at(1), .5, true, 5),
                Step.drive("go", at(1), 1, true, 5));
        command.initialize();
        held = 1;
        for (int i = 0; i < 52; i++) {
            tick(command);
            assertEquals(0, feed, 0);
        }
        assertEquals("NO_SHOT", command.step(0).reason());
        assertEquals(Result.NOT_NEEDED, command.step(1).result());
        assertEquals("STILL_LOADED", command.step(1).reason());
        assertEquals(Result.RUNNING, command.step(2).result());
    }

    @Test public void onlyNeededStepsRunAndTheLastOneStartsInTime() {
        boolean[] tilted = {false};
        AutoCycleCommand command = cycle(Step.drive("other side", at(1), 1, true, 5).onlyIf(() -> tilted[0]),
                Step.drive("same side", at(1), 1, true, 5).onlyIf(() -> !tilted[0]),
                Step.drive("late", at(1), 1, true, 5).startBefore(.5), Step.drive("home", at(0), 1, true, 5)).finishBy(() -> 1, 3);
        assertEquals(Result.NOT_NEEDED, command.step(0).result());
        assertEquals(1, command.stepIndex());
        for (int i = 0; i < 49; i++) { // 1秒より前は続ける
            pose = at(i * .01);
            tick(command);
        }
        assertEquals(1, command.stepIndex());
        tick(command);
        assertEquals("OUT_OF_TIME", command.step(1).reason());
        assertEquals(Result.SKIPPED, command.step(2).result());
        assertEquals(3, command.stepIndex());
    }
}
