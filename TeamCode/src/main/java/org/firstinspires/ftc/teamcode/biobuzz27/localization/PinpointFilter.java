package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;

/**
 * 走れるはずのない距離へ飛んだPinpointの値を1回だけ捨てる。
 * 次も飛んだ先の値なら、装置が0から数え直したと考え、restarted() で知らせる。
 */
public final class PinpointFilter {
    private static final double MAX_SPEED = 3, MAX_TURN = Math.toRadians(720); // 毎秒
    private static final double SPARE_DISTANCE = .05, SPARE_TURN = Math.toRadians(10);
    private static final double LONGEST_GAP_SECONDS = .3;

    private PinpointSample last, suspect;
    private boolean restarted;

    /** 使ってよい値ならそのまま、使わない周は null を返す。 */
    public PinpointSample check(PinpointSample sample) {
        restarted = false;
        if (sample == null || !Double.isFinite(sample.xMeters) || !Double.isFinite(sample.yMeters)
                || !Double.isFinite(sample.headingRadians)) {
            return null;
        }
        if (last == null || reachable(last, sample)) return accept(sample);
        if (suspect != null && reachable(suspect, sample)) {
            restarted = true;
            return accept(sample);
        }
        suspect = sample;
        return null;
    }

    /** 直前の check で、装置が数え直したと分かった。 */
    public boolean restarted() {
        return restarted;
    }

    private PinpointSample accept(PinpointSample sample) {
        last = sample;
        suspect = null;
        return sample;
    }

    private static boolean reachable(PinpointSample from, PinpointSample to) {
        double seconds = Math.min(LONGEST_GAP_SECONDS, (to.timeNanos - from.timeNanos) / 1e9);
        double turn = Math.abs(Math.IEEEremainder(to.headingRadians - from.headingRadians, 2 * Math.PI));
        return Math.hypot(to.xMeters - from.xMeters, to.yMeters - from.yMeters) <= SPARE_DISTANCE + MAX_SPEED * seconds
                && turn <= SPARE_TURN + MAX_TURN * seconds;
    }
}
