package org.firstinspires.ftc.teamcode.calc;

import org.firstinspires.ftc.teamcode.constants.DriveConstants;

/**
 * メカナム4輪のモーター軸回転数（RPM）。
 *
 * <p>動作確認済みの {@code Mecanum Drive Test} の計算を移したもの。
 * 値はSDKのモーター方向設定が適用される前の指令値で、後輪2つは現行コードと同じく符号を反転する。
 */
public final class MecanumMotorRpms {
    public static final MecanumMotorRpms ZERO = new MecanumMotorRpms(0, 0, 0, 0);

    public final double frontLeft;
    public final double frontRight;
    public final double rearLeft;
    public final double rearRight;

    public MecanumMotorRpms(double frontLeft, double frontRight, double rearLeft, double rearRight) {
        this.frontLeft = frontLeft;
        this.frontRight = frontRight;
        this.rearLeft = rearLeft;
        this.rearRight = rearRight;
    }

    /**
     * 機体基準の入力から4輪の出力を計算する。
     *
     * @param forward 前進が正（-1〜1）
     * @param strafe  右移動が正（-1〜1）
     * @param turn    右旋回が正（-1〜1）
     */
    public static MecanumMotorRpms fromDriverInput(double forward, double strafe, double turn) {
        double y = applyDeadzone(forward);
        double x = applyDeadzone(strafe);
        double rx = applyDeadzone(turn);

        double frontLeft = y + x + rx;
        double frontRight = y - x - rx;
        // 現行コードの後輪出力の符号を維持する
        double rearLeft = -(y - x + rx);
        double rearRight = -(y + x - rx);

        // 最大絶対値が1を超えたときだけ割る。弱い入力を最大出力に引き上げない。
        double largestMagnitude = Math.max(
                Math.max(Math.abs(frontLeft), Math.abs(frontRight)),
                Math.max(Math.abs(rearLeft), Math.abs(rearRight)));
        double divisor = Math.max(largestMagnitude, 1.0);

        double scale = DriveConstants.MAX_DRIVE_MOTOR_RPM / divisor;
        return new MecanumMotorRpms(
                frontLeft * scale, frontRight * scale, rearLeft * scale, rearRight * scale);
    }

    static double applyDeadzone(double stickValue) {
        return Math.abs(stickValue) < DriveConstants.STICK_DEADZONE ? 0.0 : stickValue;
    }

    @Override
    public String toString() {
        return String.format("FL %.0f  FR %.0f  RL %.0f  RR %.0f",
                frontLeft, frontRight, rearLeft, rearRight);
    }
}
