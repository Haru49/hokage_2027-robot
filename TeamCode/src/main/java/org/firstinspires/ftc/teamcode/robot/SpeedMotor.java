package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;

/**
 * 回転数で動かすREV HD Hexモーター1個。
 * Robot Configurationに無ければ、名前を記録して何もしない。1個欠けても残りの機構は動く。
 */
final class SpeedMotor {
    static final double TICKS_PER_TURN = 28;
    // 同じ指令は送り直さず、周期を短くする。抜けたHubが戻った時のため、時々は送る。
    private static final long RESEND_AFTER = 200 * RobotConstants.MS;

    private final DcMotorEx motor;
    private final boolean outputsEnabled;
    private double sentRpm = Double.NaN;
    private long sentAt;

    SpeedMotor(HardwareMap map, String name, DcMotorSimple.Direction direction, DcMotor.ZeroPowerBehavior whenStopped,
               double[] pidf, List<String> missing, boolean outputsEnabled) {
        this.outputsEnabled = outputsEnabled;
        motor = map.tryGet(DcMotorEx.class, name);
        if (motor == null) {
            missing.add(name);
            return;
        }
        motor.setPower(0);
        // 向きは、読むカウントと回転数の符号にも効く。出力が無効でも表示を合わせるため、先に決める。
        motor.setDirection(direction);
        if (!outputsEnabled) return;
        motor.setZeroPowerBehavior(whenStopped);
        // エンコーダーは0に戻さない。Autoで合わせたタレットの正面をTeleOpでも使うため。
        motor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (pidf != null) motor.setVelocityPIDFCoefficients(pidf[0], pidf[1], pidf[2], pidf[3]);
    }

    /** Hubに回転数を任せず、{@link #setPower} で出力を直接決める。回転数は今までどおり測れる。 */
    void useOwnControl() {
        if (motor != null && outputsEnabled) motor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
    }

    /** 出力 0〜1。useOwnControl() をしたモーターだけで使う。 */
    void setPower(double power) {
        if (motor != null) motor.setPower(outputsEnabled ? power : 0);
    }

    boolean connected() {
        return motor != null;
    }

    void setRpm(double rpm) {
        if (motor == null) return;
        if (!outputsEnabled) rpm = 0;
        long now = System.nanoTime();
        if (rpm == sentRpm && now - sentAt < RESEND_AFTER) return;
        if (rpm == 0) motor.setPower(0);
        else motor.setVelocity(rpm * TICKS_PER_TURN / 60);
        sentRpm = rpm;
        sentAt = now;
    }

    double measuredRpm() {
        return motor == null ? Double.NaN : motor.getVelocity() * 60 / TICKS_PER_TURN;
    }

    double ticks() {
        return motor == null ? Double.NaN : motor.getCurrentPosition();
    }
}
