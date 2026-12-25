package org.firstinspires.ftc.teamcode.biobuzz27.localization;

/**
 * HIVEがどちらに傾いているか。端0 = 試合開始の傾き、端1 = 反対へ傾いた後。
 *
 * <p>自分のHIVEのタグの高さから決める（HiveTagLayout）。タグが見えない間と傾いている途中は、
 * 最後に決めた端のまま撃ち続ける。操縦者が選んだ時は、自動に戻すまでそれを優先する。
 */
public final class HiveSide {
    public enum Source {
        ASSUMED("予想"), TAG("タグ"), DRIVER("手動");

        public final String label;

        Source(String label) {
            this.label = label;
        }
    }

    private int end;
    private Source source = Source.ASSUMED;
    private boolean manual;
    private Long seenAt;

    public HiveSide(int firstEnd) {
        end = firstEnd;
    }

    /** カメラごとに毎周呼ぶ。同じ画像で何度呼んでもよい。 */
    public void see(HiveTagLayout tags) {
        Long at = tags.confirmedAtNanos();
        if (at == null || tags.confirmedEnd() < 0 || (seenAt != null && at <= seenAt)) return;
        seenAt = at;
        if (manual) return;
        end = tags.confirmedEnd();
        source = Source.TAG;
    }

    /** Autoの予定。この時刻より後にタグで確かめられていなければ、予定どおり傾いたと考える。 */
    public void assumeUnlessSeenSince(int expectedEnd, long since) {
        if (manual || (seenAt != null && seenAt > since)) return;
        end = expectedEnd;
        source = Source.ASSUMED;
    }

    /** 操縦者が反対側を選んだ。 */
    public void flipByDriver() {
        end = 1 - end;
        manual = true;
        source = Source.DRIVER;
    }

    /** タグでの判断に戻す。次にタグが見えるまでは今の端のまま。 */
    public void useTags() {
        if (!manual) return;
        manual = false;
        source = Source.ASSUMED;
    }

    public int end() {
        return end;
    }

    public Source source() {
        return source;
    }

    /** 最後にタグで確かめた時刻。まだなら null。 */
    public Long seenAtNanos() {
        return seenAt;
    }
}
