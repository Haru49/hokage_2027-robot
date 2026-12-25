package org.firstinspires.ftc.teamcode.constants;

/**
 * インテイクとシューターの目標RPM・許容差・RTのしきい値・エンコーダー換算。
 *
 * <p>初版から使う値は未設定なら {@code NaN}。そのいずれかが未設定なら機構を止める。
 * 射出には、給弾中の大きな回転数低下の幅と継続時間も必要。
 * 実機用の値は {@link MechanismConstants}、PCテスト用の模擬値はテスト側に置く。
 * RPMの符号は「モーター方向 FORWARD のまま正の値を指令したときの回転」を正とする。
 */
public final class MechanismSettings {
    /** RBで回収するときのインテイクの目標RPM。 */
    public double intakeCollectRpm = Double.NaN;
    /** RTで逆転するときのインテイクの目標RPM。 */
    public double intakeReverseRpm = Double.NaN;
    /** LBでシューターに給弾するときのインテイクの目標RPM。 */
    public double intakeFeedRpm = Double.NaN;
    /** LBで射出するときのシューターの目標RPM。 */
    public double shooterTargetRpm = Double.NaN;
    /** 給弾開始時に許すシューター実測RPMと目標との差（RPM、0以上）。 */
    public double shooterToleranceRpm = Double.NaN;
    /** 給弾中に大きな低下とみなす、目標方向の回転数の不足（RPM）。 */
    public double sustainedShooterDropRpm = Double.NaN;
    /** この時間以上、回転数の大きな低下が続いたら給弾を止める（ミリ秒）。0は未設定。 */
    public long sustainedShooterDropMillis;
    /** RTの値（0〜1）がこれを超えたときだけ逆転する。 */
    public double reverseTriggerThreshold = Double.NaN;
    /** RPMを測る軸1回転あたりのインテイクのエンコーダーティック数（減速比を含む）。 */
    public double intakeEncoderTicksPerRev = Double.NaN;
    /** RPMを測る軸1回転あたりのシューターのエンコーダーティック数（減速比を含む）。 */
    public double shooterEncoderTicksPerRev = Double.NaN;

    /** 初版の機構を使うための値が設定され、範囲が正しければ true。 */
    public boolean areAllValuesSet() {
        return Double.isFinite(intakeCollectRpm)
                && Double.isFinite(intakeReverseRpm)
                && Double.isFinite(intakeFeedRpm)
                && Double.isFinite(shooterTargetRpm)
                && Double.isFinite(shooterToleranceRpm) && shooterToleranceRpm >= 0
                && Double.isFinite(reverseTriggerThreshold)
                && reverseTriggerThreshold >= 0 && reverseTriggerThreshold < 1
                && Double.isFinite(intakeEncoderTicksPerRev) && intakeEncoderTicksPerRev > 0
                && Double.isFinite(shooterEncoderTicksPerRev) && shooterEncoderTicksPerRev > 0;
    }

    /** 発射を許可するには、新しい回転数低下の判定値も設定されている必要がある。 */
    public boolean isShootingConfigured() {
        return areAllValuesSet()
                && intakeFeedRpm != 0
                && Double.isFinite(sustainedShooterDropRpm)
                && sustainedShooterDropRpm > shooterToleranceRpm
                && sustainedShooterDropRpm <= Math.abs(shooterTargetRpm)
                && sustainedShooterDropMillis > 0;
    }
}
