package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.RobotModel;
import org.junit.Test;

import static org.junit.Assert.assertArrayEquals;

public class LegacyMotorCommandsTest {
    private final RobotModel model = new RobotModel(.210,.276);
    private LegacyMotorCommands command;
    private final DriveSubsystem drive = new DriveSubsystem(model,2,.12,60,
            () -> CoordinateTransform.fromSimFieldPose(0,0,0), () -> 0L, () -> 0L,
            (pose,wheels,lookahead)->null, wheels -> command=LegacyMotorCommands.fromWheelTread(wheels,1/Math.PI,2));

    @Test public void legacyOrderAndPolarityCoverAllThreeAxesAndTheirInverses() {
        assertMotors(1,0,0,120,120,-120,-120);
        assertMotors(-1,0,0,-120,-120,120,120);
        assertMotors(0,1,0,-120,120,-120,120);
        assertMotors(0,-1,0,120,-120,120,-120);
        double yaw = 2/(model.wheelbaseMeters+model.trackWidthMeters);
        assertMotors(0,0,yaw,-120,120,120,-120);
        assertMotors(0,0,-yaw,120,-120,-120,120);
        assertMotors(0,0,0,0,0,0,0);
    }

    private void assertMotors(double x,double y,double yaw,double... expected) {
        drive.driveField(x,y,yaw);
        assertArrayEquals(expected,new double[]{command.frontLeftRpm,command.frontRightRpm,
                command.rearLeftRpm,command.rearRightRpm},1e-9);
    }
}
