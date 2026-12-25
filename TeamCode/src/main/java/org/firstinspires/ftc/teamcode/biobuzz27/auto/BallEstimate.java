package org.firstinspires.ftc.teamcode.biobuzz27.auto;

/**
 * Autoで「撃ち終わったか」を時間で決める。球のセンサーは今は付けていないため。
 * 回収したら満タン、給弾を (満タンの個数 × 1個の時間 + 余裕) だけ続けたら空、と考える。
 *
 * <p>後でカラーセンサーを足す時は、変えるのは次の3か所。
 * <ol>
 *   <li>読む所: HokageRobot.readSensors()。1周に1回だけ読む
 *   <li>渡す所: HokageAuto.run() の balls.update(...)
 *   <li>決める所: 下の held()。「球が見えない時間が続いたら0」にする。読めない時は今の時間の数え方に戻す
 * </ol>
 */
public final class BallEstimate {
    private final double secondsToEmpty;
    private double fedSeconds;
    private long last;

    public BallEstimate(int capacity, double secondsPerBall, double lastBallSeconds) {
        secondsToEmpty = capacity * secondsPerBall + lastBallSeconds;
    }

    /** 1周に1回呼ぶ。 */
    public void update(long now, boolean feeding, boolean collecting) {
        if (collecting) fedSeconds = 0;
        else if (feeding && last != 0) fedSeconds += (now - last) / 1e9;
        last = now;
    }

    /** 0 = 撃ち終わり、1 = まだある。何個あるかは分からない。 */
    public int held() {
        return fedSeconds >= secondsToEmpty ? 0 : 1;
    }
}
