package org.firstinspires.ftc.teamcode.constants;

/**
 * 実機用の機構の値。
 *
 * <p>2026-12-13 時点ですべて未確認のため {@code NaN} のまま。未設定の間、TeleOp は
 * インテイクとシューターを出力ゼロのままにし、足回りだけを動かす。
 * 値はチームで現物を確認してから入れる（team-docs/knowledge/robot/mechanisms.md）。
 */
public final class MechanismConstants {
    private MechanismConstants() {
    }

    public static MechanismSettings create() {
        MechanismSettings settings = new MechanismSettings();
        // TODO(実機確認) 回収・逆転・給弾・射出の目標RPMと回転方向
        settings.intakeCollectRpm = Double.NaN;
        settings.intakeReverseRpm = Double.NaN;
        settings.intakeFeedRpm = Double.NaN;
        settings.shooterTargetRpm = Double.NaN;
        // TODO(実機確認) 給弾を許すシューターRPMの許容差
        settings.shooterToleranceRpm = Double.NaN;
        // TODO(実機確認) 給弾中の大きなRPM低下の幅と、給弾を止めるまでの継続時間
        settings.sustainedShooterDropRpm = Double.NaN;
        settings.sustainedShooterDropMillis = 0;
        // TODO(実機確認) RTのしきい値
        settings.reverseTriggerThreshold = Double.NaN;
        // TODO(実機確認) エンコーダー接続、モーター型番、RPMを測る軸と減速比
        settings.intakeEncoderTicksPerRev = Double.NaN;
        settings.shooterEncoderTicksPerRev = Double.NaN;
        return settings;
    }
}
