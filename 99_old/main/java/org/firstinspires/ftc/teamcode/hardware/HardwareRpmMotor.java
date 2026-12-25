package org.firstinspires.ftc.teamcode.hardware;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;

/**
 * 実機のモーターをRPMで制御する。
 *
 * <p>{@code RUN_USING_ENCODER} にして {@link DcMotorEx#setVelocity(double)} でHubの速度制御を使う。
 * 方向は旧版と同じ {@code FORWARD}、ゼロ出力時は {@code BRAKE}。
 */
public class HardwareRpmMotor implements RpmMotor {
    private final DcMotorEx motor;
    private final double encoderTicksPerRev;

    /**
     * @param hardwareMapName    Robot Configurationでの名前
     * @param encoderTicksPerRev RPMを測る軸1回転あたりのエンコーダーティック数（減速比を含む）
     */
    public HardwareRpmMotor(HardwareMap hardwareMap, String hardwareMapName,
                            double encoderTicksPerRev) {
        this.encoderTicksPerRev = encoderTicksPerRev;
        motor = hardwareMap.get(DcMotorEx.class, hardwareMapName);
        motor.setDirection(DcMotorSimple.Direction.FORWARD);
        motor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        motor.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
    }

    @Override
    public void setTargetRpm(double targetRpm) {
        motor.setVelocity(rpmToTicksPerSecond(targetRpm, encoderTicksPerRev));
    }

    @Override
    public double getMeasuredRpm() {
        return ticksPerSecondToRpm(motor.getVelocity(), encoderTicksPerRev);
    }

    @Override
    public void stop() {
        motor.setPower(0.0);
    }

    static double rpmToTicksPerSecond(double rpm, double encoderTicksPerRev) {
        return rpm * encoderTicksPerRev / 60.0;
    }

    static double ticksPerSecondToRpm(double ticksPerSecond, double encoderTicksPerRev) {
        return ticksPerSecond * 60.0 / encoderTicksPerRev;
    }
}
