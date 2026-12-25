package org.firstinspires.ftc.teamcode.subsystems;

import com.seattlesolvers.solverslib.command.SubsystemBase;

import org.firstinspires.ftc.teamcode.hardware.RpmMotor;

/** シューター。目標RPMで回し、実測RPMが許容差以内かを判定する。 */
public class ShooterSubsystem extends SubsystemBase {
    private final RpmMotor motor;
    private final double toleranceRpm;
    /** 最後に指令した目標RPM。停止中は0。 */
    private double targetRpm = 0.0;
    private boolean isRunning = false;

    public ShooterSubsystem(RpmMotor motor, double toleranceRpm) {
        this.motor = motor;
        this.toleranceRpm = toleranceRpm;
    }

    public void runAtRpm(double rpm) {
        motor.setTargetRpm(rpm);
        targetRpm = rpm;
        isRunning = true;
    }

    public void stop() {
        motor.stop();
        targetRpm = 0.0;
        isRunning = false;
    }

    /** 目標RPMで回している間に、実測RPMが目標の許容差以内なら true。停止中は常に false。 */
    public boolean isAtTargetSpeed() {
        return isRunning && Math.abs(getMeasuredRpm() - targetRpm) <= toleranceRpm;
    }

    public double getTargetRpm() {
        return targetRpm;
    }

    public double getMeasuredRpm() {
        return motor.getMeasuredRpm();
    }
}
