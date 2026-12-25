package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.calc.MecanumMotorRpms;
import org.firstinspires.ftc.teamcode.constants.DriveConstants;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 実機の足回り4輪。モーター名と方向は動作確認済みの {@code Mecanum Drive Test} と同じ。
 * 全輪 {@code RUN_USING_ENCODER}、ゼロ出力時は {@code BRAKE}。
 */
public class HardwareDriveMotors implements DriveMotors {
    private final DcMotorEx frontLeftMotor;
    private final DcMotorEx frontRightMotor;
    private final DcMotorEx rearLeftMotor;
    private final DcMotorEx rearRightMotor;

    public HardwareDriveMotors(HardwareMap hardwareMap) {
        frontLeftMotor = initDriveMotor(hardwareMap, "frontLeft", DcMotorSimple.Direction.REVERSE);
        frontRightMotor = initDriveMotor(hardwareMap, "frontRight", DcMotorSimple.Direction.FORWARD);
        rearLeftMotor = initDriveMotor(hardwareMap, "rearLeft", DcMotorSimple.Direction.FORWARD);
        rearRightMotor = initDriveMotor(hardwareMap, "rearRight", DcMotorSimple.Direction.REVERSE);
    }

    @Override
    public void setMotorRpms(MecanumMotorRpms motorRpms) {
        setMotorRpm(frontLeftMotor, motorRpms.frontLeft);
        setMotorRpm(frontRightMotor, motorRpms.frontRight);
        setMotorRpm(rearLeftMotor, motorRpms.rearLeft);
        setMotorRpm(rearRightMotor, motorRpms.rearRight);
    }

    public MecanumMotorRpms getMeasuredMotorRpms() {
        return new MecanumMotorRpms(readMotorRpm(frontLeftMotor), readMotorRpm(frontRightMotor),
                readMotorRpm(rearLeftMotor), readMotorRpm(rearRightMotor));
    }

    private static void setMotorRpm(DcMotorEx motor, double targetRpm) {
        if (targetRpm == 0.0) {
            motor.setPower(0.0);
        } else {
            motor.setVelocity(HardwareRpmMotor.rpmToTicksPerSecond(
                    targetRpm, DriveConstants.DRIVE_MOTOR_TICKS_PER_REV));
        }
    }

    private static double readMotorRpm(DcMotorEx motor) {
        return HardwareRpmMotor.ticksPerSecondToRpm(
                motor.getVelocity(), DriveConstants.DRIVE_MOTOR_TICKS_PER_REV);
    }

    private static DcMotorEx initDriveMotor(HardwareMap hardwareMap, String hardwareMapName,
                                          DcMotorSimple.Direction direction) {
        DcMotorEx motor = hardwareMap.get(DcMotorEx.class, hardwareMapName);
        motor.setDirection(direction);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setPower(0.0);
        return motor;
    }
}
