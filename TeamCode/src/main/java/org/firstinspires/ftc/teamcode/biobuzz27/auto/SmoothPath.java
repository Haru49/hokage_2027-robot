package org.firstinspires.ftc.teamcode.biobuzz27.auto;

import java.util.ArrayList;
import java.util.List;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/**
 * 通る場所をなめらかな曲線でつなぎ、曲線の上の各点での速さを先に決めておく。
 *
 * <pre>
 * 1 通る場所の間を、角のない曲線（Catmull-Rom）で結び、細かい点に分ける
 * 2 急なカーブと、向きを大きく変える所では、曲がれる速さまで落とす
 * 3 終わりから逆にたどり、終点までに決めた減速度で止まれる速さにする
 * </pre>
 * 出だしの加速はここでは決めない。AutoCycleCommand が今の速さから少しずつ上げる。
 */
final class SmoothPath {
    private static final int PIECES = 24; // 通る場所の間を何個に分けるか
    // 今いる点を探す範囲[m]。経路の先の方へ一度に飛ばないようにする。
    private static final double SEARCH_AHEAD = .30;
    private static final double SKIP_NEARBY = .15;

    /** 経路の上の1点。headingは続けて数えた角度なので、±180°で飛ばない。 */
    private static final class Dot {
        final double x, y, heading;
        double along, speed, directionX, directionY, headingPerMeter;

        Dot(double x, double y, double heading) {
            this.x = x;
            this.y = y;
            this.heading = heading;
        }
    }

    private final List<Dot> dots = new ArrayList<>();
    private int near;

    /**
     * @param start        今いる場所
     * @param points       通る場所。最後が終点。向きは、となりの場所へ近い方の回り方で変わる
     * @param speed        最高速度[m/s]
     * @param acceleration 減速と、カーブで横へかけてよい加速度[m/s²]
     * @param turnRate     旋回の上限[rad/s]
     */
    SmoothPath(Pose2d start, Pose2d[] points, double speed, double endSpeed, double acceleration, double turnRate) {
        List<double[]> route = new ArrayList<>();
        add(route, start);
        for (int i = firstAhead(start, points); i < points.length; i++) add(route, points[i]);
        for (int i = 0; i + 1 < route.size(); i++) addCurve(route, i);
        if (dots.isEmpty()) dots.add(new Dot(route.get(0)[0], route.get(0)[1], route.get(0)[2]));
        measure();
        limitSpeed(speed, endSpeed, acceleration, turnRate);
    }

    /**
     * 途中から走り直す時に、もう過ぎた場所へ戻らないための、最初に向かう場所の番号。
     * すぐ近くの場所と、その次の場所の方が近くなっている場所は飛ばす。終点は飛ばさない。
     */
    private static int firstAhead(Pose2d here, Pose2d[] points) {
        int first = 0;
        while (first + 1 < points.length && (distance(here, points[first]) < SKIP_NEARBY
                || distance(here, points[first + 1]) < distance(points[first], points[first + 1]))) first++;
        return first;
    }

    private static double distance(Pose2d a, Pose2d b) {
        return Math.hypot(a.position.xMeters - b.position.xMeters, a.position.yMeters - b.position.yMeters);
    }

    private static void add(List<double[]> route, Pose2d pose) {
        double x = pose.position.xMeters, y = pose.position.yMeters, heading = pose.headingRadians;
        if (!route.isEmpty()) {
            double[] last = route.get(route.size() - 1);
            heading = last[2] + Math.IEEEremainder(heading - last[2], 2 * Math.PI);
            if (Math.hypot(x - last[0], y - last[1]) < .005) { // 同じ場所は1つにまとめる
                last[2] = heading;
                return;
            }
        }
        route.add(new double[] {x, y, heading});
    }

    /** i番目とその次の間の曲線。前後の場所も見て、つなぎ目で折れないようにする。 */
    private void addCurve(List<double[]> route, int i) {
        double[] from = route.get(i), to = route.get(i + 1);
        double[] before = i > 0 ? route.get(i - 1) : null, after = i + 2 < route.size() ? route.get(i + 2) : null;
        double span = Math.hypot(to[0] - from[0], to[1] - from[1]);
        for (int piece = i == 0 ? 0 : 1; piece <= PIECES; piece++) {
            double t = (double) piece / PIECES;
            double[] value = new double[3];
            for (int axis = 0; axis < 3; axis++) {
                double out = slope(before, from, to, axis), in = slope(from, to, after, axis);
                double t2 = t * t, t3 = t2 * t;
                value[axis] = (2 * t3 - 3 * t2 + 1) * from[axis] + (t3 - 2 * t2 + t) * span * out
                        + (3 * t2 - 2 * t3) * to[axis] + (t3 - t2) * span * in;
            }
            dots.add(new Dot(value[0], value[1], value[2]));
        }
    }

    /** middle での、1m進むごとの変化。両どなりとの傾きを、近い方を重く見て混ぜる。端では片側だけを使う。 */
    private static double slope(double[] before, double[] middle, double[] after, int axis) {
        if (before == null) return change(middle, after, axis);
        if (after == null) return change(before, middle, axis);
        double first = change(before, middle, axis), second = change(middle, after, axis);
        // 向きは、増えてから減る所で0にする。行き過ぎて戻る動きを作らない。
        if (axis == 2 && first * second <= 0) return 0;
        double a = Math.hypot(middle[0] - before[0], middle[1] - before[1]);
        double b = Math.hypot(after[0] - middle[0], after[1] - middle[1]);
        double mixed = (first * b + second * a) / (a + b);
        return axis == 2 ? Math.copySign(Math.min(Math.abs(mixed), 2 * Math.min(Math.abs(first), Math.abs(second))), mixed) : mixed;
    }

    private static double change(double[] from, double[] to, int axis) {
        return (to[axis] - from[axis]) / Math.hypot(to[0] - from[0], to[1] - from[1]);
    }

    private void measure() {
        for (int i = 1; i < dots.size(); i++) {
            Dot last = dots.get(i - 1), dot = dots.get(i);
            double length = Math.max(1e-9, Math.hypot(dot.x - last.x, dot.y - last.y));
            dot.along = last.along + length;
            dot.directionX = (dot.x - last.x) / length;
            dot.directionY = (dot.y - last.y) / length;
            dot.headingPerMeter = (dot.heading - last.heading) / length;
        }
        if (dots.size() > 1) {
            dots.get(0).directionX = dots.get(1).directionX;
            dots.get(0).directionY = dots.get(1).directionY;
            dots.get(0).headingPerMeter = dots.get(1).headingPerMeter;
        }
    }

    private void limitSpeed(double speed, double endSpeed, double acceleration, double turnRate) {
        for (int i = 0; i < dots.size(); i++) {
            Dot dot = dots.get(i), next = dots.get(Math.min(i + 1, dots.size() - 1));
            double bend = i == 0 || next == dot ? 0
                    : Math.hypot(next.directionX - dot.directionX, next.directionY - dot.directionY) / (next.along - dot.along);
            dot.speed = Math.min(speed, Math.min(Math.sqrt(acceleration / Math.max(1e-6, bend)),
                    turnRate / Math.max(1e-6, Math.abs(dot.headingPerMeter))));
        }
        Dot end = dots.get(dots.size() - 1);
        end.speed = Math.min(end.speed, endSpeed);
        for (int i = dots.size() - 2; i >= 0; i--) {
            Dot next = dots.get(i + 1);
            dots.get(i).speed = Math.min(dots.get(i).speed,
                    Math.sqrt(next.speed * next.speed + 2 * acceleration * (next.along - dots.get(i).along)));
        }
    }

    /** 今いる所に一番近い点へ進める。後ろへは戻らない。 */
    void moveTo(double x, double y) {
        double best = distance(near, x, y), start = dots.get(near).along;
        for (int i = near + 1; i < dots.size() && dots.get(i).along - start <= SEARCH_AHEAD; i++) {
            double distance = distance(i, x, y);
            if (distance > best) continue;
            best = distance;
            near = i;
        }
    }

    private double distance(int i, double x, double y) {
        return Math.hypot(dots.get(i).x - x, dots.get(i).y - y);
    }

    double remaining() { return length() - dots.get(near).along; }
    double length() { return dots.get(dots.size() - 1).along; }
    double x() { return dots.get(near).x; }
    double y() { return dots.get(near).y; }
    double heading() { return dots.get(near).heading; }
    double speed() { return dots.get(near).speed; }
    double directionX() { return dots.get(near).directionX; }
    double directionY() { return dots.get(near).directionY; }
    double headingPerMeter() { return dots.get(near).headingPerMeter; }
}
