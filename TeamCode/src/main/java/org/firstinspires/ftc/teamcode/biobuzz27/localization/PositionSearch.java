package org.firstinspires.ftc.teamcode.biobuzz27.localization;

/**
 * Autoで位置が分からなくなった時（Pinpointの途切れ）に、その場でゆっくり回ってHIVEのタグを探す。
 *
 * <pre>
 * 途切れたまま走ってしまった → 止まる → 近い方のカメラがHIVEを向く方へゆっくり回る
 *   → タグが見えたら止まり、位置が直るのを CONFIRM だけ確かめる
 *   → 途切れてから RETURN_WAIT の間にPinpointが戻らなければ、タグだけで進める（FOUND）
 *   → 回ろうとしても回れない（腕がFLOWERに入っている）なら、一度だけまっすぐ下がる
 *   → 1周しても、または合計 LIMIT 探しても見つからない → 止まったままにする（FAILED）
 * Pinpointが戻れば、どの時点でもすぐ元の動きに戻る（OFF）
 * </pre>
 * 見つかった後、Pinpointが戻らないまま動いてタグが見えなくなったら、残りの時間でもう一度探す。
 */
public final class PositionSearch {
    public enum State { OFF, SEARCHING, FOUND, FAILED }

    // 【調整】回る速さ。速いと画像がぶれて、タグの位置を計算に使えない（RobotConstants.Camera.MAX_TURN_DEG_PER_S より遅くする）。
    static final double TURN = Math.toRadians(40);
    private static final long STOP_FOR = 300_000_000L, CONFIRM = 500_000_000L, GIVE_UP_ON_TAG = 1_000_000_000L;
    static final long LIMIT = 10_000_000_000L;
    private static final long RETURN_WAIT = 2_500_000_000L;
    // これだけ回ろうとしても ほとんど向きが変わらなければ、何かに引っかかっている。その時に下がる時間と速さ[m/s]。
    private static final long BLOCKED = 700_000_000L, BACK_OUT = 900_000_000L;
    private static final double BARELY = Math.toRadians(5), BACK_OUT_SPEED = .25;

    private State state = State.OFF;
    private long last, lostAt, stoppedAt, searched, correctedSince, visibleSince, turningFor, backUntil;
    private double lastHeading, turned, turnRate, forward;
    private boolean backedOut;
    private int direction;

    /**
     * 1周に1回呼ぶ。
     *
     * @param measured    Pinpointが届いている
     * @param known       届いていないが、位置は分かっている（直してから動いていない、または最近タグで直した）
     * @param visible     タグが見えている
     * @param correctedAt 最後にタグで位置を直した時刻
     * @param heading     今の向き[rad]。分からなければ NaN
     * @param turnToView  近い方のカメラがHIVEを向くまでの角度[rad]。左が正。分からなければ NaN
     */
    public void update(long now, boolean measured, boolean known, boolean visible, long correctedAt,
                       double heading, double turnToView) {
        long passed = state == State.OFF ? 0 : now - last;
        last = now;
        turnRate = forward = 0;
        if (measured) {
            state = State.OFF;
            return;
        }
        if (state == State.FAILED || known && state != State.SEARCHING) return;
        if (state == State.FOUND && !Double.isFinite(heading)) {
            state = State.FAILED; // 向きを測る物が無いので、場所が分かっても走れない
            return;
        }
        if (state != State.SEARCHING) {
            if (state == State.OFF) {
                searched = turningFor = backUntil = 0;
                turned = 0;
                backedOut = false;
                lostAt = now;
            }
            state = State.SEARCHING;
            stoppedAt = now;
            lastHeading = Double.NaN;
            correctedSince = visibleSince = -1;
            direction = turnToView < 0 ? -1 : 1;
        }
        searched += passed;
        double change = Math.IEEEremainder(heading - lastHeading, 2 * Math.PI);
        if (Double.isFinite(change)) turned += Math.abs(change);
        lastHeading = heading;

        if (correctedAt < stoppedAt + STOP_FOR) correctedSince = -1; // 止まる前に見たタグは使わない
        else if (correctedSince < 0) correctedSince = now;
        if (!visible) visibleSince = -1;
        else if (visibleSince < 0) visibleSince = now;
        // 見えているのに直らないタグにはこだわらず、同じ時間だけ回ってから、もう一度止まって見る。
        else if (now - visibleSince >= GIVE_UP_ON_TAG) visibleSince = now + GIVE_UP_ON_TAG;

        if (now < backUntil) {
            forward = -BACK_OUT_SPEED;
            stoppedAt = now;
        } else if (correctedSince >= 0 && now - correctedSince >= CONFIRM && now - lostAt >= RETURN_WAIT) {
            state = State.FOUND;
        } else if (turned >= 2 * Math.PI || searched >= LIMIT) {
            state = State.FAILED;
        } else if (now - stoppedAt >= STOP_FOR && correctedSince < 0
                && !(visible && now >= visibleSince)) {
            turnRate = direction * TURN;
            turningFor += passed;
            if (Double.isFinite(heading) && !backedOut && turningFor >= BLOCKED && turned < BARELY) {
                backedOut = true;
                backUntil = now + BACK_OUT;
            }
        }
    }

    public State state() {
        return state;
    }

    /** 探している間と、見つからずに止まっている間。ほかの動きをしない。 */
    public boolean active() {
        return state == State.SEARCHING || state == State.FAILED;
    }

    /** 車体を回す速さ[rad/s]。左が正。 */
    public double turnRate() {
        return turnRate;
    }

    /** 車体の前へ動く速さ[m/s]。引っかかった所から下がる時だけ負になる。 */
    public double forward() {
        return forward;
    }

    /** 探すために回った角度[rad]と、かかった時間[秒]。 */
    public double turnedRadians() {
        return turned;
    }

    public double seconds() {
        return searched / 1e9;
    }
}
