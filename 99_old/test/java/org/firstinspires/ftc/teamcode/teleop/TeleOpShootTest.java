package org.firstinspires.ftc.teamcode.teleop;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertSame;

import java.util.ArrayList;
import java.util.List;
import java.util.concurrent.TimeUnit;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.calc.MecanumMotorRpms;
import org.firstinspires.ftc.teamcode.constants.MechanismConstants;
import org.firstinspires.ftc.teamcode.constants.MechanismSettings;
import org.firstinspires.ftc.teamcode.hardware.RpmMotor;
import org.firstinspires.ftc.teamcode.subsystems.TargetReadiness;
import org.junit.After;
import org.junit.Before;
import org.junit.Test;

public class TeleOpShootTest {
    // 共有版の参考値。低下幅と継続時間はPCテスト用の仮値。
    private static final double TARGET_RPM = 5500;
    private static final double FEED_RPM = 2000;
    private static final double COLLECT_RPM = 2500;
    private static final double REVERSE_RPM = -2000;
    private static final double SUSTAINED_DROP_RPM = 700;
    private static final long SUSTAINED_DROP_MILLIS = 200;

    private final List<String> stopEvents = new ArrayList<>();
    private final FakeMotor intake = new FakeMotor("intake");
    private final FakeMotor shooter = new FakeMotor("shooter");
    private final Gamepad gamepad = new Gamepad();
    private MecanumMotorRpms driveOutput;
    private long nowNanos;
    private boolean hoodAtTarget;
    private boolean turretAtTarget;
    private TeleOpRobot robot;

    @Before
    public void resetScheduler() {
        CommandScheduler.getInstance().reset();
    }

    @After
    public void clearScheduler() {
        CommandScheduler.getInstance().reset();
    }

    @Test
    public void feedingWaitsForHoldTimeRpmHoodAndTurret() {
        startRobot(testSettings());
        shooter.measuredRpm = TARGET_RPM;
        hoodAtTarget = true;
        turretAtTarget = true;
        gamepad.left_bumper = true;
        tick(0);
        assertRpm(0, TARGET_RPM);
        tick(499);
        assertRpm(0, TARGET_RPM);

        shooter.measuredRpm = TARGET_RPM - 201;
        tick(1);
        assertRpm(0, TARGET_RPM);
        shooter.measuredRpm = TARGET_RPM + 201;
        tick(0);
        assertRpm(0, TARGET_RPM);

        shooter.measuredRpm = TARGET_RPM - 200;
        hoodAtTarget = false;
        tick(0);
        assertRpm(0, TARGET_RPM);
        hoodAtTarget = true;
        turretAtTarget = false;
        tick(0);
        assertRpm(0, TARGET_RPM);
        turretAtTarget = true;
        tick(0);
        assertRpm(FEED_RPM, TARGET_RPM);
    }

    @Test
    public void feedingToleratesSmallAndShortDropsButStopsForContinuousLargeDrop() {
        startRobot(testSettings());
        beginFeeding();
        shooter.measuredRpm = TARGET_RPM - SUSTAINED_DROP_RPM + 1;
        tick(1);
        tick(1000);
        assertRpm(FEED_RPM, TARGET_RPM);

        shooter.measuredRpm = TARGET_RPM - SUSTAINED_DROP_RPM;
        tick(1);
        tick(SUSTAINED_DROP_MILLIS - 1);
        assertRpm(FEED_RPM, TARGET_RPM);
        shooter.measuredRpm = TARGET_RPM - 300;
        tick(1);
        assertRpm(FEED_RPM, TARGET_RPM);

        shooter.measuredRpm = TARGET_RPM - SUSTAINED_DROP_RPM;
        tick(1);
        tick(SUSTAINED_DROP_MILLIS - 1);
        assertRpm(FEED_RPM, TARGET_RPM);
        tick(1);
        assertRpm(0, TARGET_RPM);

        shooter.measuredRpm = TARGET_RPM + 201;
        tick(1);
        assertRpm(0, TARGET_RPM);
        shooter.measuredRpm = TARGET_RPM + 200;
        turretAtTarget = false;
        tick(1);
        assertRpm(0, TARGET_RPM);
        turretAtTarget = true;
        tick(1);
        assertRpm(FEED_RPM, TARGET_RPM);
    }

    @Test
    public void dropDetectionUsesDirectionOfNegativeTargetRpm() {
        MechanismSettings settings = testSettings();
        settings.shooterTargetRpm = -TARGET_RPM;
        startRobot(settings);
        hoodAtTarget = true;
        turretAtTarget = true;
        shooter.measuredRpm = -TARGET_RPM;
        gamepad.left_bumper = true;
        tick(0);
        tick(500);
        assertRpm(FEED_RPM, -TARGET_RPM);

        shooter.measuredRpm = -TARGET_RPM + SUSTAINED_DROP_RPM;
        tick(1);
        tick(SUSTAINED_DROP_MILLIS);
        assertRpm(0, -TARGET_RPM);
    }

    @Test
    public void releaseStopsIntakeImmediatelyAndShooterAfterHalfSecond() {
        startRobot(testSettings());
        beginFeeding();
        stopEvents.clear();
        gamepad.left_bumper = false;
        tick(0);
        assertRpm(0, TARGET_RPM);
        assertEquals(MechanismMode.SHOOT_STOPPING, robot.getMechanismMode());
        assertEquals("intake", stopEvents.get(0));
        tick(499);
        assertRpm(0, TARGET_RPM);
        assertFalse(stopEvents.contains("shooter"));
        tick(1);
        assertRpm(0, 0);
        assertEquals(MechanismMode.STOPPED, robot.getMechanismMode());
        assertEquals("shooter", stopEvents.get(stopEvents.size() - 1));
    }

    @Test
    public void releasingBeforeHoldTimeNeverFeeds() {
        startRobot(testSettings());
        hoodAtTarget = true;
        turretAtTarget = true;
        shooter.measuredRpm = TARGET_RPM;
        gamepad.left_bumper = true;
        tick(0);
        tick(499);
        gamepad.left_bumper = false;
        tick(1);
        assertRpm(0, TARGET_RPM);
        tick(500);
        assertRpm(0, 0);
    }

    @Test
    public void rePressDuringStopDelayKeepsShooterRunningAndRestartsHoldTimer() {
        startRobot(testSettings());
        beginFeeding();
        stopEvents.clear();
        gamepad.left_bumper = false;
        tick(0);
        gamepad.left_bumper = true;
        tick(499);
        assertRpm(0, TARGET_RPM);
        tick(499);
        assertRpm(0, TARGET_RPM);
        tick(1);
        assertRpm(FEED_RPM, TARGET_RPM);
        assertFalse(stopEvents.contains("shooter"));
    }

    @Test
    public void stopAllZerosBothMechanismsAndDriveImmediately() {
        startRobot(testSettings());
        gamepad.left_stick_y = -1;
        beginFeeding();
        assertEquals(4000, driveOutput.frontLeft, 0);
        assertEquals(4000, driveOutput.frontRight, 0);
        assertEquals(-4000, driveOutput.rearLeft, 0);
        assertEquals(-4000, driveOutput.rearRight, 0);
        robot.stopAll();
        assertRpm(0, 0);
        assertSame(MecanumMotorRpms.ZERO, driveOutput);
    }

    @Test
    public void stopAllInterruptsShooterStopDelayImmediately() {
        startRobot(testSettings());
        beginFeeding();
        gamepad.left_bumper = false;
        tick(0);
        assertRpm(0, TARGET_RPM);
        robot.stopAll();
        assertRpm(0, 0);
        assertEquals(MechanismMode.STOPPED, robot.getMechanismMode());
    }

    @Test
    public void reversePreemptsShootingEvenDuringStopDelay() {
        startRobot(testSettings());
        beginFeeding();
        gamepad.left_bumper = false;
        tick(0);
        gamepad.right_bumper = true;
        gamepad.right_trigger = 1;
        tick(1);
        assertRpm(REVERSE_RPM, 0);
        gamepad.left_bumper = true;
        tick(500);
        assertRpm(REVERSE_RPM, 0);
        gamepad.right_trigger = 0;
        tick(0);
        assertRpm(0, TARGET_RPM);
        tick(500);
        assertRpm(FEED_RPM, TARGET_RPM);
    }

    @Test
    public void collectStillWorksAndResumesAfterShooterStops() {
        startRobot(testSettings());
        gamepad.right_bumper = true;
        tick(0);
        assertRpm(COLLECT_RPM, 0);
        beginFeeding();
        gamepad.left_bumper = false;
        tick(0);
        assertRpm(0, TARGET_RPM);
        tick(500);
        assertRpm(0, 0);
        tick(0);
        assertRpm(COLLECT_RPM, 0);
        gamepad.right_bumper = false;
        tick(0);
        assertRpm(0, 0);
    }

    @Test
    public void missingDropTuningOnlyDisablesShootingWhenOtherSettingsArePresent() {
        MechanismSettings settings = testSettings();
        settings.sustainedShooterDropRpm = Double.NaN;
        assertFalse(settings.isShootingConfigured());
        startRobot(settings);
        gamepad.left_bumper = true;
        tick(0);
        tick(1000);
        assertRpm(0, 0);

        gamepad.left_bumper = false;
        gamepad.right_bumper = true;
        tick(0);
        assertRpm(COLLECT_RPM, 0);
    }

    @Test
    public void defaultHardwareSettingsDoNotEnableEitherMechanism() {
        startRobot(MechanismConstants.create());
        hoodAtTarget = true;
        turretAtTarget = true;
        gamepad.left_bumper = true;
        gamepad.right_bumper = true;
        gamepad.right_trigger = 1;
        tick(0);
        tick(1000);
        assertFalse(robot.isMechanismEnabled());
        assertRpm(0, 0);
    }

    @Test
    public void unavailablePositionFeedbackNeverPermitsFeeding() {
        robot = new TeleOpRobot(gamepad, rpms -> driveOutput = rpms, intake, shooter,
                testSettings(), TargetReadiness.UNAVAILABLE, TargetReadiness.UNAVAILABLE, () -> nowNanos);
        shooter.measuredRpm = TARGET_RPM;
        gamepad.left_bumper = true;
        tick(0);
        tick(500);
        assertRpm(0, TARGET_RPM);
    }

    private void startRobot(MechanismSettings settings) {
        robot = new TeleOpRobot(gamepad, rpms -> driveOutput = rpms, intake, shooter,
                settings, () -> hoodAtTarget, () -> turretAtTarget, () -> nowNanos);
    }

    private void beginFeeding() {
        hoodAtTarget = true;
        turretAtTarget = true;
        shooter.measuredRpm = TARGET_RPM;
        gamepad.left_bumper = true;
        tick(0);
        tick(500);
        assertRpm(FEED_RPM, TARGET_RPM);
    }

    private void tick(long elapsedMillis) {
        nowNanos += TimeUnit.MILLISECONDS.toNanos(elapsedMillis);
        CommandScheduler.getInstance().run();
    }

    private void assertRpm(double expectedIntakeRpm, double expectedShooterRpm) {
        assertEquals("intake command", expectedIntakeRpm, intake.targetRpm, 0);
        assertEquals("shooter command", expectedShooterRpm, shooter.targetRpm, 0);
    }

    private static MechanismSettings testSettings() {
        MechanismSettings settings = new MechanismSettings();
        settings.intakeCollectRpm = COLLECT_RPM;
        settings.intakeReverseRpm = REVERSE_RPM;
        settings.intakeFeedRpm = FEED_RPM;
        settings.shooterTargetRpm = TARGET_RPM;
        settings.shooterToleranceRpm = 200;
        settings.sustainedShooterDropRpm = SUSTAINED_DROP_RPM;
        settings.sustainedShooterDropMillis = SUSTAINED_DROP_MILLIS;
        settings.reverseTriggerThreshold = 0.1;
        settings.intakeEncoderTicksPerRev = 28;
        settings.shooterEncoderTicksPerRev = 28;
        return settings;
    }

    private final class FakeMotor implements RpmMotor {
        private final String name;
        private double targetRpm;
        private double measuredRpm;

        FakeMotor(String name) {
            this.name = name;
        }

        @Override
        public void setTargetRpm(double targetRpm) {
            this.targetRpm = targetRpm;
        }

        @Override
        public double getMeasuredRpm() {
            return measuredRpm;
        }

        @Override
        public void stop() {
            targetRpm = 0;
            stopEvents.add(name);
        }
    }
}
