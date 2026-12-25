package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.hardware.DriveMotors;
import org.firstinspires.ftc.teamcode.calc.MecanumMotorRpms;

/** メカナム足回り。機体基準の入力を4輪の出力に変えて指令する。 */
public class DriveSubsystem extends SubsystemBase {
    private final DriveMotors motors;
    private MecanumMotorRpms lastMotorRpms = MecanumMotorRpms.ZERO;

    public DriveSubsystem(DriveMotors motors) {
        this.motors = motors;
    }

    /**
     * @param forward 前進が正（-1〜1）
     * @param strafe  右移動が正（-1〜1）
     * @param turn    右旋回が正（-1〜1）
     */
    public void drive(double forward, double strafe, double turn) {
        setMotorRpms(MecanumMotorRpms.fromDriverInput(forward, strafe, turn));
    }

    public void stop() {
        setMotorRpms(MecanumMotorRpms.ZERO);
    }

    public MecanumMotorRpms getLastMotorRpms() {
        return lastMotorRpms;
    }

    private void setMotorRpms(MecanumMotorRpms motorRpms) {
        motors.setMotorRpms(motorRpms);
        lastMotorRpms = motorRpms;
    }
}
