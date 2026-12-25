package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

/**
 * 球が1個通ったことを、シューターの回転数がガクッと落ちたことで見つける。
 *
 * <p>使い道は2つ。
 * <ul>
 *   <li>次の球が届く頃になっても回転数が戻っていなければ、給弾を少しだけ待たせる（{@link #needsWait}）。
 *   <li>「何rpm落ちて、何秒で戻ったか」を画面に出す。実機の調整に使う。
 * </ul>
 * 電池が弱くて目標まで回らない時も働くように、目標だけでなく「球の前に実際に出ていた回転数」とも比べる。
 */
public final class BallDropWatch {
    // 狙いがこれより大きく変わった時[rpm]は、落ちたのではなく目標が変わっただけ。
    private static final double NEW_TARGET_RPM = 50;
    // 電池が弱くて目標に届かない時は、球の前に出ていた一番速い回転数との差がこれより小さければ[rpm]、戻ったと考える。
    private static final double RECOVERED_WEAK_RPM = 20;

    private final double dropRpm, recoveredRpm;
    private final long travelNanos, longestWaitNanos;

    private double target;
    private boolean atSpeed;      // 今の目標に一度は届いたか
    private double fastest;       // 今の目標になってから、実際に出た一番速い回転数
    private boolean recovering;   // 球で落ちて、まだ戻っていない
    private long ballAt;          // 最後の球が通った時刻
    private double before, lowest, highestAfter;
    private double lastDropRpm = Double.NaN, lastRecoverySeconds = Double.NaN;

    /**
     * @param dropRpm          目標か、球の前の回転数よりこれだけ下がったら、球が通ったと考える
     * @param recoveredRpm     目標との差がこれより小さければ、戻ったと考える
     * @param travelNanos      球が通ってから、次の球がまだ届かない時間。この間は給弾を止めない
     * @param longestWaitNanos 給弾を待たせる一番長い時間。過ぎたら、戻っていなくても送る
     */
    public BallDropWatch(double dropRpm, double recoveredRpm, long travelNanos, long longestWaitNanos) {
        this.dropRpm = dropRpm;
        this.recoveredRpm = recoveredRpm;
        this.travelNanos = travelNanos;
        this.longestWaitNanos = longestWaitNanos;
    }

    /** 1周に1回呼ぶ。シューターを止めている間は targetRpm を0にする。 */
    public void update(long now, double targetRpm, double measuredRpm) {
        if (Math.abs(targetRpm - target) > NEW_TARGET_RPM) {
            atSpeed = recovering = false;
            before = fastest = 0;
        }
        target = targetRpm;
        if (targetRpm <= 0 || Double.isNaN(measuredRpm)) return;

        fastest = Math.max(fastest, measuredRpm);
        boolean reachedTarget = measuredRpm >= targetRpm - recoveredRpm;
        if (reachedTarget || recovering && measuredRpm >= fastest - RECOVERED_WEAK_RPM) {
            if (recovering) {
                lastDropRpm = before - lowest;
                lastRecoverySeconds = (now - ballAt) / 1e9;
            }
            recovering = false;
            atSpeed |= reachedTarget;
            before = measuredRpm;
        } else if (!recovering) {
            if (atSpeed && measuredRpm < targetRpm - dropRpm || measuredRpm < before - dropRpm) ballPassed(now, measuredRpm);
            else before = Math.max(before, measuredRpm); // 回り始めの途中や、目標まで回らない時
        } else if (now - ballAt >= travelNanos && measuredRpm < highestAfter - dropRpm) {
            before = highestAfter; // 戻りきる前に、もう1個通った
            ballPassed(now, measuredRpm);
        } else if (measuredRpm < lowest) {
            lowest = highestAfter = measuredRpm; // まだ落ちている途中
        } else {
            highestAfter = Math.max(highestAfter, measuredRpm);
        }
    }

    private void ballPassed(long now, double measuredRpm) {
        recovering = true;
        ballAt = now;
        lowest = highestAfter = measuredRpm;
    }

    /** 次の球が届く頃なのに、まだ回転数が戻っていない。長くても longestWaitNanos だけ。 */
    public boolean needsWait(long now) {
        long since = now - ballAt;
        return recovering && since >= travelNanos && since < travelNanos + longestWaitNanos;
    }

    /** 最後の1発で落ちた回転数。まだ無ければ NaN。 */
    public double lastDropRpm() {
        return lastDropRpm;
    }

    /** 最後の1発の後、回転数が戻るまでの時間[秒]。まだ無ければ NaN。 */
    public double lastRecoverySeconds() {
        return lastRecoverySeconds;
    }
}
