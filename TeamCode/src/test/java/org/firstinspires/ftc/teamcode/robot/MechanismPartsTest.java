package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.auto.BallEstimate;
import org.firstinspires.ftc.teamcode.robot.IntakeFeedMotor.Use;
import org.junit.Test;

public class MechanismPartsTest {
    private static final long MS = 1_000_000;
    private double output;

    @Test public void sharedMotorFollowsThePriorityAndReturnsToCollecting() {
        IntakeFeedMotor motor = new IntakeFeedMotor(2500, -2000, rpm -> output = rpm);
        assertEquals(Use.STOPPED, motor.update(false, 0));
        motor.setCollect(true);
        assertEquals(Use.COLLECTING, motor.update(false, 0));
        assertEquals(2500, output, 0);
        assertEquals(Use.WAITING_TO_FEED, motor.update(true, 0));
        assertEquals(0, output, 0);
        assertEquals(Use.FEEDING, motor.update(true, 1900));
        assertEquals(1900, output, 0);
        motor.setReverse(true);
        assertEquals(Use.REVERSING, motor.update(true, 1900));
        assertEquals(-2000, output, 0);
        motor.setReverse(false);
        assertEquals(Use.COLLECTING, motor.update(false, 0));
    }

    @Test public void hoodAngleIsEstimatedFromTheTimeSinceTheCommand() {
        HoodServo hood = new HoodServo(0, .004, 26, 50, position -> output = position);
        hood.update(0);
        hood.setDegrees(10); // 最初は一番遠い26°から動くと考える
        assertEquals(.04, output, 1e-12);
        hood.update(200 * MS);
        assertEquals(16, hood.estimatedDegrees(), 1e-9);
        hood.update(400 * MS);
        assertEquals(10, hood.estimatedDegrees(), 1e-9);
        hood.setDegrees(40);
        assertEquals(26 * .004, output, 1e-12);
    }

    @Test public void hoodCommandStartsAtTheMeasuredBottomInEitherDirection() {
        HoodServo rising = new HoodServo(.3, .004, 26, 50, position -> output = position);
        rising.setDegrees(0);
        assertEquals(.3, output, 1e-12);
        rising.setDegrees(10);
        assertEquals(.34, output, 1e-12);
        HoodServo reversed = new HoodServo(.3, -.004, 26, 50, position -> output = position);
        reversed.setDegrees(10);
        assertEquals(.26, output, 1e-12);
        reversed.setDegrees(40);
        assertEquals("上限で止まる", .3 - 26 * .004, output, 1e-12);
    }

    @Test public void hoodCommandFollowsTheServoDataAndStopsAtTheMechanism() {
        HoodServo hood = new HoodServo(RobotConstants.Hood.BOTTOM_POSITION, RobotConstants.Hood.commandPerDeg(),
                RobotConstants.Hood.MAX_DEG, RobotConstants.Hood.SPEED_DEG_PER_S, position -> output = position);
        for (double asked : new double[] {0, 26, 90}) {
            hood.setDegrees(asked);
            // SDKは指令0〜1を600〜2400 µsにし、am-5217aは500〜2500 µsで1800°動く。フードは歯車の先。
            double servoDeg = (output - RobotConstants.Hood.BOTTOM_POSITION) * (2400 - 600) * 1800 / (2500 - 500);
            assertEquals(Math.min(26, asked), Math.abs(servoDeg) / RobotConstants.Hood.SERVO_DEG_PER_HOOD_DEG, 1e-9);
        }
    }

    @Test public void autoCountsFeedingTimeOnly() {
        BallEstimate balls = new BallEstimate(4, .5, .3);
        long now = 0;
        for (int i = 0; i < 100; i++) balls.update(now += 20 * MS, false, false);
        for (int i = 0; i < 114; i++) balls.update(now += 20 * MS, true, false);
        assertEquals(1, balls.held());
        for (int i = 0; i < 2; i++) balls.update(now += 20 * MS, true, false);
        assertEquals(0, balls.held());
        balls.update(now += 20 * MS, false, true);
        assertEquals(1, balls.held());
    }
}
