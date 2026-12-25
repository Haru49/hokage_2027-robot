package org.firstinspires.ftc.teamcode.robot;

import java.util.function.DoubleConsumer;

/**
 * フード。角度を指令値に直してサーボへ送る。
 * <pre>
 *   指令値 = 一番下(0°)の指令値 + フードの角度 × 1°ぶんの指令値
 * </pre>
 * 値は全部 RobotConstants.Hood にある。角度は照準の計算が毎周決めるので、撃つ時に人が入力する物はない。
 *
 * <p>今の角度は「指令を出してからの時間 × 速さ」で見積もる。引っかかっていても気づけない。
 * 後でサーボの4本目の線（位置が読める線）をつないだら、estimatedDegrees() が読んだ角度を返すように変える。
 * 使う側（Launcher の feedback）はそのままでよい。
 */
public final class HoodServo {
    private final DoubleConsumer servoPosition;
    private final double bottomPosition, positionPerDeg, maxDeg, degPerSecond;
    private double targetDeg = Double.NaN, estimatedDeg = Double.NaN;
    private long updatedAt;

    /** @param positionPerDeg フード1°ぶんの指令値。負なら、指令値を減らすとフードが上がる */
    public HoodServo(double bottomPosition, double positionPerDeg, double maxDeg, double degPerSecond,
                     DoubleConsumer servoPosition) {
        this.bottomPosition = bottomPosition;
        this.positionPerDeg = positionPerDeg;
        this.maxDeg = maxDeg;
        this.degPerSecond = degPerSecond;
        this.servoPosition = servoPosition;
    }

    /** 1周に1回、照準の前に呼んで見積もりを進める。 */
    public void update(long now) {
        double step = degPerSecond * (now - updatedAt) / 1e9;
        updatedAt = now;
        if (Double.isNaN(targetDeg)) return;
        double left = targetDeg - estimatedDeg;
        estimatedDeg = Math.abs(left) <= step ? targetDeg : estimatedDeg + Math.copySign(step, left);
    }

    public void setDegrees(double degrees) {
        targetDeg = Math.max(0, Math.min(maxDeg, degrees));
        // 最初は今の角度を知らないので、一番遠い端から動くと考える。
        if (Double.isNaN(estimatedDeg)) estimatedDeg = targetDeg > maxDeg / 2 ? 0 : maxDeg;
        servoPosition.accept(bottomPosition + targetDeg * positionPerDeg);
    }

    public double estimatedDegrees() {
        return estimatedDeg;
    }
}
