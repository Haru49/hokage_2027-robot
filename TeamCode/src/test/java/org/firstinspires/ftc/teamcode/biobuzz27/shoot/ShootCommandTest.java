package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

import com.seattlesolvers.solverslib.command.CommandScheduler;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallFlight;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallisticSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem.Ball;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem.Feedback;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.FieldMap;
import org.junit.Test;

import static java.lang.Math.toRadians;
import static org.junit.Assert.*;

public class ShootCommandTest {
    private static final long MS = 1_000_000;
    private static final double RPM = 5500, FEED = 2000, HOOD = toRadians(10);
    private long now;
    private boolean held, override, aimLost, wheelStillSlow;
    private Ball ball = Ball.YELLOW;
    private double measured = RPM, ticks, hoodMeasured = HOOD, bearing;
    private double feed, shooter, turretRate;
    private Double hoodTarget;
    private RuntimeException feedStopFailure;

    private final AimSolver aim = new AimSolver(CoordinateTransform.fromSimFieldPose(0, 0, 0),
            60 * MS, 0, toRadians(26), 6000, new AimSolver.Sample(.8, HOOD, RPM),
            new AimSolver.Sample(1.2, HOOD, RPM));

    private final Object encoderEpoch = new Object();
    private final TurretSubsystem.Config turretConfig = new TurretSubsystem.Config(
            toRadians(-190), toRadians(190), 360, 1, 1, 2, 8, 10, toRadians(.5));
    private final TurretSubsystem turret = new TurretSubsystem(TurretSubsystem.Reference.verified(turretConfig,
            new TurretSubsystem.EncoderSample(0,0,encoderEpoch), 360/(2*Math.PI),
            toRadians(-200), toRadians(200), .1, 200*MS, 800*MS, 50*MS), value -> turretRate = value);

    private final LauncherSubsystem launcher = new LauncherSubsystem(new LauncherSubsystem.Config(
            FEED, 200, toRadians(.75), toRadians(3), toRadians(15), 500 * MS, 500 * MS)
            .pausingFeedWhile(time -> wheelStillSlow), turret, new LauncherSubsystem.Output() {
        @Override public void feedMotorRpm(double rpm) {
            if (rpm == 0 && feedStopFailure != null) throw feedStopFailure;
            feed = rpm;
        }
        @Override public void shooterMotorRpm(double rpm) { shooter = rpm; }
        @Override public void hoodRadians(Double target) { hoodTarget = target; }
    });

    private final ShootCommand command = new ShootCommand(launcher, () -> now, () -> held, () -> override,
            time -> aimLost ? null : aim.solve(time, CoordinateTransform.fromSimFieldPose(0, 0, 0), time,
                    new Point2d(Math.cos(toRadians(bearing)), Math.sin(toRadians(bearing)))),
            () -> new Feedback(new TurretSubsystem.EncoderSample(now,ticks,encoderEpoch), hoodMeasured, measured, ball));

    private void step(long milliseconds) {
        now = milliseconds * MS;
        command.execute();
    }

    private void beginFeeding() {
        held = true;
        for (int t = 0; t < 500; t += 20) {
            step(t);
            assertEquals(0, feed, 0);
            assertEquals(RPM, shooter, 1e-9);
        }
        step(500);
        assertEquals(FEED, feed, 0);
    }

    @Test public void releaseDelayAndRepressSequence() {
        beginFeeding();
        held = false;
        step(520);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        step(1019);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        held = true;
        step(1020);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        for (int t = 1040; t < 1520; t += 20) step(t);
        step(1520);
        assertEquals(FEED, feed, 0);
        held = false;
        step(1540);
        step(2039);
        assertEquals(RPM, shooter, 1e-9);
        step(2040);
        assertEquals(0, shooter, 0);
        assertEquals(0, feed, 0);
    }

    @Test public void nearHiveAxisKeepsHoodCommandContinuousAndReleasesBothTargets() {
        BallisticSolver solver = new BallisticSolver(CoordinateTransform.fromSimFieldPose(0, 0, 0), 60 * MS,
                new BallisticSolver.Launcher(.058, .1919, -.059, .086, toRadians(77), 5.6 / 5500,
                        toRadians(26), 2500, 6000, new BallFlight(.071, .0249, .47, 1.2)), .08, .45);
        BallisticSolver.Opening opening = new FieldMap(Alliance.RED).opening(0);
        double[] distances = {0, 1e-6, -1e-6, 0};
        AimSolver.Solution shot = null;
        for (double delta : distances) {
            now += 20 * MS;
            shot = solver.solve(now, CoordinateTransform.fromSimFieldPose(
                    opening.center.xMeters, opening.center.yMeters + delta, 0), now, opening, 0, 0);
            assertEquals(delta == 0 ? AimSolver.ShotReason.DIRECTLY_BELOW : AimSolver.ShotReason.TOO_CLOSE,
                    shot.shotReason);
            assertEquals(delta != 0, Double.isFinite(shot.bearingRadians));
            assertFalse(shot.hasShotSolution());
            launcher.update(now, true, shot, new Feedback(
                    new TurretSubsystem.EncoderSample(now, 0, encoderEpoch), hoodMeasured, measured, ball));
            assertEquals(6000, shooter, 0);
            assertEquals("フード指令 [°]、位置差 [m] = " + delta, 0, Math.toDegrees(hoodTarget), .01);
            assertEquals(0, feed, 0);
        }
        launcher.follow(now += 20 * MS, shot, null);
        assertNull(hoodTarget);
        assertEquals(6000, shooter, 0);
        launcher.follow(now + 500 * MS, shot, null);
        assertNull(hoodTarget);
        assertEquals(0, shooter, 0);
    }

    @Test public void onlyALargeAimErrorPausesARunningBurstAndItResumesByItself() {
        beginFeeding();
        int time = 460;
        for (double error : new double[] {5, -14.9, 15}) {
            ticks = error;
            step(time += 60);
            assertEquals(FEED, feed, 0);
        }
        ticks = 15.1;
        step(660);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        ticks = 3.1; // A paused burst needs the start accuracy again.
        step(680);
        assertEquals(0, feed, 0);
        ticks = 3;
        step(700);
        assertEquals(FEED, feed, 0);
    }

    @Test public void waitsForTheWheelInsideABurstAndGoesOnWithTheSameBurst() {
        beginFeeding();
        wheelStillSlow = true;
        step(520);
        assertEquals("給弾だけ止める", 0, feed, 0);
        assertEquals("シューターは回し続ける", RPM, shooter, 1e-9);
        assertEquals(LauncherSubsystem.Phase.FEEDING, launcher.phase());
        measured = RPM - 300; // 撃ち始めの条件（±200）は見直さない
        wheelStillSlow = false;
        step(540);
        assertEquals(FEED, feed, 0);
        wheelStillSlow = override = true;
        step(560);
        assertEquals("強制発射は待たない", FEED, feed, 0);
    }

    @Test public void rpmDropAndLostSensorsNeverPauseARunningBurst() {
        beginFeeding();
        int time = 500;
        for (double rpm : new double[] {4000, Double.NaN}) {
            measured = rpm;
            hoodMeasured = Double.NaN;
            ball = Ball.UNKNOWN;
            for (int i = 0; i < 100; i++) {
                step(time += 20);
                assertEquals(FEED, feed, 0);
            }
        }
    }

    @Test public void lostAimPausesFeedButKeepsTheWheelSpinning() {
        beginFeeding();
        aimLost = true;
        step(520);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        aimLost = false;
        step(540);
        assertEquals(FEED, feed, 0);
    }

    @Test public void overrideFeedsAtOnceWithoutReadinessButNeverANectar() {
        override = true;
        measured = 0;
        ticks = 40;
        step(0);
        assertEquals(FEED, feed, 0);
        ball = Ball.OTHER;
        step(20);
        assertEquals(0, feed, 0);
        override = false;
        ball = Ball.YELLOW;
        step(40);
        assertEquals(0, feed, 0);
    }

    @Test public void unwindingPausesImmediatelyAndReleasePreventsRestart() {
        bearing = 189;
        ticks = 189;
        beginFeeding();
        bearing = -169;
        step(520);
        assertEquals(TurretSubsystem.Status.UNWINDING, launcher.tracking().status);
        assertTrue(turretRate < 0);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        ticks = -168;
        step(540);
        assertEquals(0, feed, 0); // The selected long path is still active.
        ticks = -169;
        step(560);
        assertEquals(FEED, feed, 0);
        bearing = 171;
        step(580);
        held = false;
        step(600);
        ticks = 171;
        step(610);
        assertEquals(0, feed, 0);
        assertEquals(RPM, shooter, 1e-9);
        step(1100);
        assertEquals(0, shooter, 0);
    }

    @Test public void nectarPausesTheBurstAndAnUnknownColorDoesNot() {
        beginFeeding();
        ball = Ball.OTHER;
        step(520);
        assertEquals(0, feed, 0);
        assertEquals(LauncherSubsystem.FeedStatus.WRONG_BALL, launcher.feedStatus());
        for (Ball allowed : new Ball[] {Ball.YELLOW, Ball.UNKNOWN}) {
            ball = allowed;
            step(540);
            assertEquals(FEED, feed, 0);
        }
    }

    @Test public void startNeedsABallHoodAndRpm() {
        held = true;
        for (int t = 0; t < 500; t += 20) step(t);
        ball = Ball.EMPTY;
        step(600);
        assertEquals(0, feed, 0);
        ball = Ball.YELLOW;
        hoodMeasured = Double.NaN;
        step(620);
        assertEquals(0, feed, 0);
        hoodMeasured = HOOD;
        measured = Double.NaN;
        step(640);
        assertEquals(0, feed, 0);
        measured = RPM - 201;
        step(660);
        assertEquals(0, feed, 0);
        measured = RPM - 200;
        step(680);
        assertEquals(FEED, feed, 0);
    }

    @Test public void interruptionZerosEverything() {
        beginFeeding();
        CommandScheduler scheduler = CommandScheduler.getInstance();
        try {
            command.schedule();
            scheduler.run();
            assertEquals(RPM, shooter, 1e-9);
            command.cancel();
            assertEquals(0, turretRate, 0);
            assertEquals(0, feed, 0);
            assertEquals(0, shooter, 0);
            assertNull(hoodTarget);
        } finally {
            scheduler.reset();
        }
    }

    @Test public void failedFeedStopStillRequestsTheOtherThreeStops() {
        beginFeeding();
        bearing = 2;
        step(520);
        assertNotEquals(0,turretRate,0);
        feedStopFailure = new IllegalStateException("test feed sink rejected zero");
        assertSame(feedStopFailure,assertThrows(IllegalStateException.class,()->command.end(true)));
        assertEquals(0,shooter,0);
        assertEquals(0,turretRate,0);
        assertNull(hoodTarget);
    }

    @Test public void aSampleReadAfterTheClockIsNotTreatedAsFuture() {
        // Reading the encoder takes time, so its capture time is later than the start of the cycle.
        ShootCommand reading = new ShootCommand(launcher, () -> now, () -> true, () -> false,
                time -> aim.solve(time, CoordinateTransform.fromSimFieldPose(0, 0, 0), time, new Point2d(1, 0)),
                () -> new Feedback(new TurretSubsystem.EncoderSample(now += 3 * MS, ticks, encoderEpoch), hoodMeasured, measured, ball));
        reading.execute();
        assertEquals(TurretSubsystem.Status.ALIGNED, launcher.tracking().status);
    }

    private LauncherSubsystem robotLauncher() {
        return new LauncherSubsystem(new LauncherSubsystem.Config(FEED, 200, toRadians(.75), toRadians(3), toRadians(15), 0, 0)
                .fireAnywayAfter(1500 * MS).overrideSpinUp(2000, 800 * MS), turret, new LauncherSubsystem.Output() {
                    @Override public void feedMotorRpm(double rpm) { feed = rpm; }
                    @Override public void shooterMotorRpm(double rpm) { shooter = rpm; }
                    @Override public void hoodRadians(Double target) { }
                });
    }

    private void robotUpdate(LauncherSubsystem robot, long milliseconds, boolean forced) {
        now = milliseconds * MS;
        robot.update(now, true, forced, aim.solve(now, CoordinateTransform.fromSimFieldPose(0, 0, 0), now, new Point2d(1, 0)),
                new Feedback(new TurretSubsystem.EncoderSample(now, ticks, encoderEpoch), hoodMeasured, measured, Ball.UNKNOWN));
    }

    @Test public void aShotThatNeverGetsReadyIsFiredAfterTheLongestWait() {
        LauncherSubsystem robot = robotLauncher();
        measured = 4500;
        robotUpdate(robot, 0, false);
        robotUpdate(robot, 1499, false);
        assertEquals(0, feed, 0);
        ticks = 20; // Still turning to the target: this one is worth waiting for.
        robotUpdate(robot, 1520, false);
        assertEquals(0, feed, 0);
        ticks = 5;
        robotUpdate(robot, 1540, false);
        assertEquals(FEED, feed, 0);
    }

    @Test public void theOverrideWaitsBrieflyForTheWheel() {
        LauncherSubsystem robot = robotLauncher();
        measured = 0;
        robotUpdate(robot, 0, true);
        assertEquals(0, feed, 0);
        measured = 2000;
        robotUpdate(robot, 20, true);
        assertEquals(FEED, feed, 0);
        robot.stop();
        measured = Double.NaN;
        robotUpdate(robot, 100, true);
        assertEquals(0, feed, 0);
        robotUpdate(robot, 900, true);
        assertEquals(FEED, feed, 0);
    }

    @Test public void alwaysAimingTurnsTheTurretWithoutTheButtonAndTheButtonOnlyFires() {
        ShootCommand always = new ShootCommand(launcher, () -> now, () -> held,
                time -> aimLost ? null : aim.solve(time, CoordinateTransform.fromSimFieldPose(0, 0, 0), time,
                        new Point2d(Math.cos(toRadians(bearing)), Math.sin(toRadians(bearing)))),
                () -> new Feedback(new TurretSubsystem.EncoderSample(now, ticks, encoderEpoch), hoodMeasured, measured, ball))
                .alwaysAiming();
        bearing = 40;
        always.execute();
        assertTrue(turretRate > 0);
        assertEquals("シューターは回さない", 0, shooter, 0);
        assertEquals(0, feed, 0);
        assertEquals(LauncherSubsystem.Phase.IDLE, launcher.phase());

        ticks = 40;
        held = true;
        for (int t = 20; t <= 520; t += 20) { now = t * MS; always.execute(); }
        assertEquals(FEED, feed, 0);
        held = false;
        bearing = 0;
        now = 540 * MS;
        always.execute();
        assertEquals("離したらすぐ給弾を止める", 0, feed, 0);
        assertTrue("離しても追い続ける", turretRate < 0);
        assertEquals(RPM, shooter, 1e-9);
        now = 1041 * MS;
        always.execute();
        assertEquals(0, shooter, 0);
        assertTrue(turretRate < 0);

        aimLost = true;
        now = 1060 * MS;
        always.execute();
        assertEquals(0, turretRate, 0);
    }
}
