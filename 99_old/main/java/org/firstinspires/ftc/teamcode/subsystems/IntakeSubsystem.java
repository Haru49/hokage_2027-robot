package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.hardware.RpmMotor;

/** インテイク。回収・逆転・シューターへの給弾に使う。 */
public class IntakeSubsystem extends SubsystemBase {
    private final RpmMotor motor;
    /** 最後に指令した目標RPM。停止中は0。 */
    private double targetRpm = 0.0;

    public IntakeSubsystem(RpmMotor motor) {
        this.motor = motor;
    }

    public void runAtRpm(double rpm) {
        motor.setTargetRpm(rpm);
        targetRpm = rpm;
    }

    public void stop() {
        motor.stop();
        targetRpm = 0.0;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getMeasuredRpm() {
        return motor.getMeasuredRpm();
    }
}
