package org.firstinspires.ftc.teamcode.robot;

import java.util.function.DoubleConsumer;

/**
 * 回収と給弾で共用する1個のモーター。何に使うかはここだけで決める。
 *
 * <pre>
 * 優先順  1 逆転      Bを押している間。詰まりを吐き出す
 *         2 給弾      発射の準備がそろった
 *         3 給弾待ち  発射の準備中と、離してからシューターが止まるまで。回すと球が勝手に出るので止める
 *         4 回収      インテークがON
 *         5 停止
 * </pre>
 * インテークのON/OFFは、発射や逆転の間も覚えている。終われば自分で回収に戻る。
 */
public final class IntakeFeedMotor {
    public enum Use {
        REVERSING("逆転"), FEEDING("給弾"), WAITING_TO_FEED("給弾待ち"), COLLECTING("回収"), STOPPED("停止");

        public final String label;

        Use(String label) {
            this.label = label;
        }
    }

    private final DoubleConsumer motorRpm;
    private final double collectRpm, reverseRpm;
    private boolean collectOn, reverse;
    private Use use = Use.STOPPED;

    public IntakeFeedMotor(double collectRpm, double reverseRpm, DoubleConsumer motorRpm) {
        this.collectRpm = collectRpm;
        this.reverseRpm = reverseRpm;
        this.motorRpm = motorRpm;
    }

    public void setCollect(boolean on) {
        collectOn = on;
    }

    public boolean collectOn() {
        return collectOn;
    }

    public void setReverse(boolean held) {
        reverse = held;
    }

    /**
     * 1周に1回、全部の要求が決まった後に呼ぶ。
     *
     * @param shooterActive 発射の準備中、発射中、シューターが止まるのを待っている間
     * @param feedRpm       発射側が求める給弾の回転数。0なら送らない
     */
    public Use update(boolean shooterActive, double feedRpm) {
        use = reverse ? Use.REVERSING
                : feedRpm > 0 ? Use.FEEDING
                : shooterActive ? Use.WAITING_TO_FEED
                : collectOn ? Use.COLLECTING
                : Use.STOPPED;
        motorRpm.accept(use == Use.REVERSING ? reverseRpm
                : use == Use.FEEDING ? feedRpm
                : use == Use.COLLECTING ? collectRpm : 0);
        return use;
    }

    public Use use() {
        return use;
    }
}
