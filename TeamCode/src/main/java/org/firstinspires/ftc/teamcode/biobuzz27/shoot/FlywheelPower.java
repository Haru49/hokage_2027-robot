package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

/**
 * シューターの回転数を保つための、モーターの出力(0〜1)を計算する。
 *
 * <p>3つの考えを足し合わせる。
 * <ol>
 *   <li>先に分かっている分（フィードフォワード）: その回転数で回り続けるのに要る出力。落ちるのを待たずに、最初から出す。
 *   <li>足りない分（P）: 球で落ちたら、落ちた分だけ出力を足す。強めなので、大きく落ちた時は全開(1.0)になる。
 *   <li>電池の補正: 電池が減ると同じ出力でも遅くなるので、12 Vとの比で増やす。
 * </ol>
 * 1発で落ちる量はプログラムでは減らせない（球を押した分だけ必ず遅くなる）。ここで速くできるのは、戻る方。
 */
public final class FlywheelPower {
    private static final double NOMINAL_VOLTS = 12;

    private final double startPower, powerPerRpm, powerPerRpmError;

    /**
     * @param startPower       回り始めるのに要る出力（12 Vの時）
     * @param powerPerRpm      1 rpmごとに要る出力（12 Vの時）
     * @param powerPerRpmError 目標より1 rpm遅いごとに足す出力
     */
    public FlywheelPower(double startPower, double powerPerRpm, double powerPerRpmError) {
        this.startPower = startPower;
        this.powerPerRpm = powerPerRpm;
        this.powerPerRpmError = powerPerRpmError;
    }

    /** この電池で、全開にして保てる一番速い回転数。 */
    public double fastestRpm(double batteryVolts) {
        return (batteryVolts / NOMINAL_VOLTS - startPower) / powerPerRpm;
    }

    /** 回転数を測れない時(NaN)は、先に分かっている分だけで回し続ける。 */
    public double power(double targetRpm, double measuredRpm, double batteryVolts) {
        if (!(targetRpm > 0)) return 0;
        double keep = (startPower + powerPerRpm * targetRpm) * NOMINAL_VOLTS / batteryVolts;
        double error = Double.isNaN(measuredRpm) ? 0 : targetRpm - measuredRpm;
        // 速すぎる時も逆向きには回さない。0で空回りさせて待つ。
        return Math.max(0, Math.min(1, keep + powerPerRpmError * error));
    }
}
