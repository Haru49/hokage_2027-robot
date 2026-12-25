package org.firstinspires.ftc.teamcode.biobuzz27.localization;

/**
 * 撃つ前に、HIVEのタグがカメラに写る向きまで車体を回す。カメラは車体に固定なので、タレットだけがHIVEを向いても写らない。
 *
 * <pre>
 * 撃つボタンを押した時にタグが見えている → 何もしない
 * 見えていない → 近い方のカメラがHIVEを向くよう回る → 見えたら止まり、位置が直るのを CONFIRM だけ待つ → 撃つ
 * 写るはずの向きで WAIT 待っても見えない、または全部で LIMIT たった → あきらめて、そのまま撃つ
 * </pre>
 * 1回押す間に行うのは1回だけ。wanted が false になれば（ボタンを離す、スティックを動かす）すぐやめる。
 */
public final class TagLook {
    private static final long CONFIRM = 500_000_000L, WAIT = 500_000_000L, LIMIT = 2_000_000_000L;
    // 写る範囲の中心からこの角度の中なら写るはず。水平の画角70°と仰角45°からシムの形で計算すると40〜50°なので、狭い方を使う。
    static final double HALF_VIEW = Math.toRadians(40);
    // 回る時は、ぎりぎりで止まらないように、ここまで中へ入れる。
    static final double WELL_INSIDE = Math.toRadians(20);
    // 速く回るとタグの位置を計算に使えないので、写る範囲では遅くする。
    private static final double FAST = Math.toRadians(150), SLOW = Math.toRadians(40), SLOWING = 4;

    private final double[] viewCenters;
    private boolean finished, looking;
    private long startedAt, correctedSince, facingSince;
    private boolean turning;
    private double turnRate;
    private int direction;

    /** @param viewCenters 車体に固定したカメラごとの、HIVEのタグが写る範囲の中心[rad]。1台も無ければ何もしない。 */
    public TagLook(double... viewCenters) {
        this.viewCenters = viewCenters.clone();
    }

    /**
     * 1周に1回呼ぶ。
     *
     * @param wanted    撃つボタンを押していて、スティックは動かしていない
     * @param visible   今、タグが見えている（位置がまだ直っていなくてもよい）
     * @param corrected 最近、タグで位置を直せた
     * @param bearing   機体から見たHIVEの向き[rad]。左が正。分からなければ NaN
     */
    public void update(long now, boolean wanted, boolean visible, boolean corrected, double bearing) {
        if (!wanted || viewCenters.length == 0 || !Double.isFinite(bearing)) {
            reset();
            return;
        }
        if (finished) return;
        if (!looking) {
            if (corrected) {
                finish();
                return;
            }
            looking = true;
            startedAt = now;
            correctedSince = facingSince = -1;
            turning = Math.abs(turnToward(bearing)) > HALF_VIEW;
            direction = turnToward(bearing) < 0 ? -1 : 1;
        }
        if (!corrected) correctedSince = -1;
        else if (correctedSince < 0) correctedSince = now;
        if (now - startedAt >= LIMIT || corrected && now - correctedSince >= CONFIRM) {
            finish();
            return;
        }
        double left = direction * turnToward(bearing) - WELL_INSIDE; // あとどれだけ回るか。反対へは回らない
        if (visible || left <= 0) turning = false;
        if (turning || visible) facingSince = -1;
        else if (facingSince < 0) facingSince = now;
        else if (now - facingSince >= WAIT) {
            finish();
            return;
        }
        double outside = Math.max(0, left - (HALF_VIEW - WELL_INSIDE));
        turnRate = turning ? direction * Math.min(FAST, SLOW + SLOWING * outside) : 0;
    }

    /** 近い方のカメラの正面にHIVEが来るまで、車体を回す角度[rad]。左が正。 */
    public double turnToward(double bearing) {
        double nearest = Double.POSITIVE_INFINITY;
        for (double center : viewCenters) {
            double turn = Math.IEEEremainder(bearing - center, 2 * Math.PI);
            if (Math.abs(turn) < Math.abs(nearest)) nearest = turn;
        }
        return nearest;
    }

    private void finish() {
        reset();
        finished = true;
    }

    public void reset() {
        finished = looking = false;
        turnRate = 0;
    }

    /** タグを見ようとしている間。この間は撃つのを待つ。 */
    public boolean looking() {
        return looking;
    }

    /** 車体を回す速さ[rad/s]。左が正。 */
    public double turnRate() {
        return turnRate;
    }
}
