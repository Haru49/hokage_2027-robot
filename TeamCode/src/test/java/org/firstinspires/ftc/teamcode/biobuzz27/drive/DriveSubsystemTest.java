package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import static org.junit.Assert.assertArrayEquals;
import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertThrows;
import static org.junit.Assert.assertTrue;

import org.junit.Test;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem.WheelSpeeds;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;

public class DriveSubsystemTest {
    private Pose2d pose = CoordinateTransform.fromSimFieldPose(1, 2, 0);
    private Long sampleTime = 50L;
    private long now = 50L;
    private WheelSpeeds wheels;
    private int predictions;
    private DriveSubsystem.CollisionPredictor predictor = (start, targets, seconds) -> null;
    private final DriveSubsystem drive = new DriveSubsystem(new RobotModel(.210, .276), 1, .12, 60,
            () -> pose, () -> sampleTime, () -> now, (start, targets, seconds) -> {
                predictions++;
                return predictor.obstruction(start, targets, seconds);
            }, speeds -> wheels = speeds);

    @Test
    public void explicitOperatorModeUsesCurrentBodyInputAndRestoresFieldAtNeutral() {
        double[] axis = {0, .4, .2};
        boolean[] fresh = {false};
        predictor = (start, targets, seconds) -> "wall";
        FieldDriveCommand command = new FieldDriveCommand(drive,
                () -> axis[0], () -> axis[1], () -> axis[2], 1, 1, .05,
                () -> fresh[0], () -> true);
        sampleTime = null;
        command.execute();
        assertEquals("ROBOT_DRIVING", command.status());
        checkWheels(.3514, .4486, .3514, .4486);
        assertEquals(0, predictions);

        fresh[0] = true;
        sampleTime = now;
        command.execute();
        assertEquals("ROBOT_DRIVING", command.status());
        assertEquals(0, predictions);
        axis[1] = axis[2] = 0;
        command.execute();
        checkWheels(0, 0, 0, 0);
        axis[1] = .4;
        command.execute();
        assertEquals("wall", command.status());
        checkWheels(0, 0, 0, 0);
        assertEquals(1, predictions);

        assertEquals("DRIVING", drive.driveManual(0, .4, 0, true, false));
        assertEquals(1, predictions);
        assertEquals("wall", drive.driveField(0, .4, 0));
        assertEquals(2, predictions);
    }

    @Test
    public void forwardLeftAndCcwHavePhysicalWheelSigns() {
        drive.driveField(.4, 0, 0);
        checkWheels(.4, .4, .4, .4);
        drive.driveField(0, .4, 0);
        checkWheels(-.4, .4, .4, -.4);
        drive.driveField(0, 0, 1);
        checkWheels(-.243, .243, -.243, .243);
    }

    @Test
    public void rotationChangesTheWheelsForTheSameFieldMotion() {
        drive.driveField(.4, 0, 0);
        checkWheels(.4, .4, .4, .4);
        pose = CoordinateTransform.fromSimFieldPose(1, 2, 90);
        drive.driveField(.4, 0, 0);
        checkWheels(.4, -.4, -.4, .4);
    }

    @Test
    public void limitScalesAllWheelsAndPassesThoseTargetsToPrediction() {
        predictor = (start, targets, seconds) -> {
            assertEquals(pose, start);
            assertEquals(.12, seconds, 0);
            assertEquals(1, targets.frontRight, 1e-12);
            return null;
        };
        drive.driveField(1, 1, 1 / .243);
        checkWheels(-1.0 / 3, 1, 1.0 / 3, 1.0 / 3);
    }

    @Test
    public void blockedRequestStopsAndReverseIsReevaluated() {
        predictor = (start, targets, seconds) -> targets.frontLeft > 0 ? "HIVE" : null;
        assertEquals("HIVE", drive.driveField(.4, 0, 0));
        checkWheels(0, 0, 0, 0);
        assertEquals("DRIVING", drive.driveField(-.4, 0, 0));
        checkWheels(-.4, -.4, -.4, -.4);
    }

    @Test
    public void missingOldAndFutureSamplesStopAndFreshSampleResumes() {
        sampleTime = null;
        assertEquals("NO_FRESH_POSE", drive.driveField(.4, 0, 0));
        sampleTime = 0L;
        now = 61;
        assertEquals("NO_FRESH_POSE", drive.driveField(.4, 0, 0));
        sampleTime = 62L;
        assertEquals("NO_FRESH_POSE", drive.driveField(.4, 0, 0));
        checkWheels(0, 0, 0, 0);
        assertEquals(0, predictions);
        now = 62;
        assertEquals("DRIVING", drive.driveField(.4, 0, 0));
    }

    @Test
    public void deadbandReleaseInvalidInputAndCancellationZeroTheWheels() {
        double[] axis = {.8};
        FieldDriveCommand command = new FieldDriveCommand(drive, () -> axis[0], () -> 0, () -> 0, .5, 1, .05);
        assertTrue(command.getRequirements().contains(drive));
        command.execute();
        checkWheels(.4, .4, .4, .4);
        axis[0] = .03;
        command.execute();
        checkWheels(0, 0, 0, 0);
        assertEquals("IDLE", command.status());
        axis[0] = Double.NaN;
        command.execute();
        assertEquals("INVALID_INPUT", command.status());
        axis[0] = 1.5;
        command.execute();
        checkWheels(.5, .5, .5, .5);
        command.end(true);
        checkWheels(0, 0, 0, 0);
    }

    @Test
    public void manualTranslationAndRotationBothStopWhenPinpointExpires() {
        FieldDriveCommand command = new FieldDriveCommand(drive, () -> .4, () -> .3, () -> .2, .5, 1, .05);
        command.execute();
        assertEquals("DRIVING",command.status());
        now=111;
        command.execute();
        assertEquals("NO_FRESH_POSE",command.status());
        checkWheels(0,0,0,0);
        sampleTime=now;
        command.execute();
        assertEquals("DRIVING",command.status());
    }

    @Test
    public void predictorFailureClearsPreviousTargets() {
        drive.driveField(.4, 0, 0);
        predictor = (start, targets, seconds) -> { throw new IllegalStateException("map unavailable"); };
        assertThrows(IllegalStateException.class, () -> drive.driveField(.4, 0, 0));
        checkWheels(0, 0, 0, 0);
    }

    private void checkWheels(double fl, double fr, double rl, double rr) {
        assertArrayEquals(new double[]{fl, fr, rl, rr},
                new double[]{wheels.frontLeft, wheels.frontRight, wheels.rearLeft, wheels.rearRight}, 1e-12);
    }
}
