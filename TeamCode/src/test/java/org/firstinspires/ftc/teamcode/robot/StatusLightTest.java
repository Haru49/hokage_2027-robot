package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.List;
import java.util.concurrent.atomic.AtomicLong;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimState;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.junit.Test;

public class StatusLightTest {
    private static TurretSubsystem.Tracking tracking(double bearingDegrees) {
        Object epoch = new Object();
        TurretSubsystem.Config config = new TurretSubsystem.Config(-Math.PI, Math.PI, 360, 1, 1, 3, 10, 10, .01)
                .waitingAtSeam(.03, .17, 0);
        TurretSubsystem turret = new TurretSubsystem(TurretSubsystem.Reference.verified(config,
                new TurretSubsystem.EncoderSample(0, 0, epoch), 360 / (2 * Math.PI), -3.3, 3.3, .1, 10, 20, 10), rate -> { });
        return turret.track(1, new TurretSubsystem.EncoderSample(1, 170, epoch), Math.toRadians(bearingDegrees));
    }

    @Test public void oneStateIsChosenInOrderOfImportance() {
        TurretSubsystem.Tracking near = tracking(160), around = tracking(-150);
        assertEquals(AimState.WAITING, AimState.of(false, null, false, false, true, true));
        assertEquals(AimState.UNAVAILABLE, AimState.of(true, null, true, true, true, true));
        assertEquals(AimState.TAG, AimState.of(true, near, false, false, true, true));
        assertEquals(AimState.ODOMETRY, AimState.of(true, near, false, false, false, true));
        assertEquals(AimState.UNSURE, AimState.of(true, near, false, false, false, false));
        assertEquals("タグで直した直後は信用できる", AimState.TAG, AimState.of(true, near, false, false, true, false));
        assertEquals("信用できない間は、そろっていても緑にしない", BlinkinPattern.ORANGE, StatusLight.color(AimState.UNSURE, true));
        assertEquals("タグが見えていても回り直しを先に出す", AimState.UNWINDING, AimState.of(true, around, false, false, true, true));
        assertEquals(AimState.FIXED, AimState.of(true, near, false, true, true, true));
        assertEquals(AimState.MANUAL, AimState.of(true, near, true, true, true, true));
    }

    @Test public void solidColorsDistinguishTrackingAndAnAlignedShotAndRateLimitChanges() {
        List<BlinkinPattern> sent = new ArrayList<>();
        AtomicLong now = new AtomicLong();
        StatusLight light = new StatusLight(sent::add, now::get);
        light.show(AimState.ODOMETRY, false);
        now.set(249 * RobotConstants.MS);
        light.show(AimState.TAG, false);
        now.set(250 * RobotConstants.MS);
        light.show(AimState.TAG, false);
        now.set(500 * RobotConstants.MS);
        light.show(AimState.TAG, true);
        now.set(750 * RobotConstants.MS);
        light.show(AimState.UNWINDING, true);
        light.off();
        assertEquals(Arrays.asList(BlinkinPattern.BLUE, BlinkinPattern.AQUA, BlinkinPattern.GREEN,
                BlinkinPattern.YELLOW, BlinkinPattern.BLACK), sent);
    }

    @Test public void absentLightNeedsNoOutput() {
        StatusLight absent = new StatusLight(null, () -> 0);
        absent.show(AimState.TAG, true);
        absent.off();
    }
}
