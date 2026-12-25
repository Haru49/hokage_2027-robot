package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import static org.junit.Assert.*;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.junit.Test;

public class DriveStickTest {
    private static final long MS = 1_000_000;

    @Test public void rampsUpButStopsAndReversesAtOnce() {
        DriveStick stick = new DriveStick(.05, .4, 1.6, 1.8);
        long now = 0;
        stick.update(now, 0, 0, 0, false);
        stick.update(now += 20 * MS, 1, 0, 0, false);
        assertEquals(.032, stick.forward(), 1e-9);
        for (int i = 0; i < 50; i++) stick.update(now += 20 * MS, 1, 0, 0, false);
        assertEquals(1, stick.forward(), 0);
        stick.update(now += 20 * MS, 1, 0, 0, true);
        assertEquals(.4, stick.forward(), 0);
        stick.update(now += 20 * MS, -1, 0, 0, false);
        assertEquals(0, stick.forward(), 0);
        stick.update(now += 20 * MS, .04, Double.NaN, 0, false);
        assertEquals(0, stick.forward(), 0);
        assertEquals(0, stick.right(), 0);
    }

    @Test public void stickUpIsTheDirectionTheDriverFacesOnlyWhileThePoseIsKnown() {
        DriveSubsystem.WheelSpeeds[] wheels = new DriveSubsystem.WheelSpeeds[1];
        Pose2d facingX = CoordinateTransform.fromSimFieldPose(0, 0, 0), facingY = CoordinateTransform.fromSimFieldPose(0, 0, 90);
        Pose2d[] pose = {facingX};
        boolean[] known = {true};
        DriveSubsystem drive = new DriveSubsystem(new RobotModel(.21, .276), 2, .12, 60, () -> pose[0], () -> 0L, () -> 0L,
                (start, targets, seconds) -> null, value -> wheels[0] = value);
        FieldDriveCommand red = new FieldDriveCommand(drive, () -> 0, () -> 1, () -> 0, 1, 1, 0, () -> known[0], () -> false)
                .drivenFacing(0);
        red.execute(); // 場の+Xへ。機体も+Xを向いているので前進
        assertEquals(1, wheels[0].frontLeft, 1e-9);
        assertEquals(1, wheels[0].frontRight, 1e-9);
        pose[0] = facingY; // 機体が左を向けば、右への横移動になる
        red.execute();
        assertEquals(1, wheels[0].frontLeft, 1e-9);
        assertEquals(-1, wheels[0].frontRight, 1e-9);
        known[0] = false; // 位置が不明なら機体の前
        red.execute();
        assertEquals(1, wheels[0].frontRight, 1e-9);
    }
}
