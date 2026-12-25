package org.firstinspires.ftc.teamcode.biobuzz27.aim;

/**
 * 飛んでいる球の動き。重力と空気抵抗だけを考える（球の回転で曲がる分は入っていない）。
 *
 * <p>空気抵抗は、球の速さの2乗に比例して、進む向きの反対に働く。
 * <pre>
 *   減速[m/s²] = dragPerMeter × 速さ²
 *   dragPerMeter = 空気の重さ × 抵抗係数 × 球の断面積 ÷ (2 × 球の重さ)
 * </pre>
 * 速さが変わると抵抗も変わるので、1つの式では着く場所を出せない。0.04秒ずつ進めて計算する。
 * 抵抗係数を0にすると、重力だけの放物線の式とぴったり同じになる。
 */
public final class BallFlight {
    static final double GRAVITY = 9.80665;
    // 1歩の時間[秒]。半分の時刻の加速度を使うので、この粗さでも、0.001秒ずつ進めた時との差は1 rpmより小さい。
    static final double STEP = .04;

    final double radius, dragPerMeter;

    /** 長さはm、重さはkg、空気の重さはkg/m³。dragCoefficient を0にすると抵抗なし。 */
    public BallFlight(double diameter, double mass, double dragCoefficient, double airDensity) {
        if (!(diameter > 0) || !(mass > 0) || !(dragCoefficient >= 0) || !(airDensity >= 0)) {
            throw new IllegalArgumentException("Invalid ball");
        }
        radius = diameter / 2;
        dragPerMeter = airDensity * dragCoefficient * Math.PI * radius * radius / (2 * mass);
    }

    /** 飛んでいる1個の球。x, y は床の上の場所、z は高さ。横から見るだけの計算では y を0のままにする。 */
    static final class Ball {
        private final double dragPerMeter;
        double x, y, z, vx, vy, vz;
        // 次の1歩で使う加速度。
        double ax, ay, az;

        Ball(BallFlight flight) {
            dragPerMeter = flight.dragPerMeter;
        }

        void start(double x, double y, double z, double vx, double vy, double vz) {
            this.x = x;
            this.y = y;
            this.z = z;
            this.vx = vx;
            this.vy = vy;
            this.vz = vz;
        }

        /** これから seconds の間の加速度を決める。真ん中の時刻の速さを見積もって使うと、ずっと正確になる。 */
        void prepare(double seconds) {
            double drag = dragPerMeter * Math.sqrt(vx * vx + vy * vy + vz * vz), half = seconds / 2;
            double mx = vx - drag * vx * half, my = vy - drag * vy * half, mz = vz - (GRAVITY + drag * vz) * half;
            drag = dragPerMeter * Math.sqrt(mx * mx + my * my + mz * mz);
            ax = -drag * mx;
            ay = -drag * my;
            az = -GRAVITY - drag * mz;
        }

        /** prepare() で決めた加速度のまま、seconds だけ進める。 */
        void move(double seconds) {
            x += (vx + ax * seconds / 2) * seconds;
            y += (vy + ay * seconds / 2) * seconds;
            z += (vz + az * seconds / 2) * seconds;
            vx += ax * seconds;
            vy += ay * seconds;
            vz += az * seconds;
        }
    }
}
