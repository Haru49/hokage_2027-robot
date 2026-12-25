package org.firstinspires.ftc.teamcode.biobuzz27.aim;

/** HIVEのCELLの形状。寸法はFTC-simの viewer/hive.js と viewer/cell.js に合わせる。 */
public final class CellClearance {
    private static final double PIVOT_HEIGHT = 1.1163224;
    private static final double COS_TILT = Math.sqrt(3) / 2, SIN_TILT = .5;
    private static final double MOUTH = .5447, BACK = .2397;
    private static final double CONTACT_MARGIN = .00025;
    private static final double[][] OPENING = {
            {-.2286, -.0378}, {.2286, -.0378}, {.254, -.0099}, {.254, .1489}, {.243, .172},
            {.0149, .3182}, {-.0149, .3182}, {-.243, .172}, {-.254, .1489}, {-.254, -.0099}
    };
    private static final double[][] OUTSIDE = {
            {-.2286, -.048}, {.2286, -.048}, {.2667, -.0099}, {.2667, .1489}, {.2491, .181},
            {.0205, .327}, {-.0205, .327}, {-.2491, .181}, {-.2667, .1489}, {-.2667, -.0099}
    };

    private final double targetX, neighborX;
    private final int targetSide, neighborSide;

    /** Xは支点の場座標。持ち上がった側は手前が-1、奥が+1。 */
    public CellClearance(double targetX, int targetSide, double neighborX, int neighborSide) {
        this.targetX = targetX;
        this.targetSide = targetSide;
        this.neighborX = neighborX;
        this.neighborSide = neighborSide;
    }

    /** 球が、どこにも触れずに口の中まで入るか。ball は発射した時の場所と速さで渡す（中で進めるので変わる）。 */
    boolean clears(BallFlight.Ball ball, double radius) {
        boolean wasOutside = false;
        while (true) {
            // q は口に垂直な向きの位置。球の後ろ側まで口を通り過ぎたら、入ったとみなす。
            double q = targetSide * COS_TILT * ball.y + SIN_TILT * (ball.z - PIVOT_HEIGHT);
            double vq = targetSide * COS_TILT * ball.vy + SIN_TILT * ball.vz;
            boolean outside = q > MOUTH - radius;
            wasOutside |= outside;
            if (!outside && vq < 0) return wasOutside; // 口より外へ一度も出ないまま落ちたら、入らない

            double height = ball.z - PIVOT_HEIGHT;
            double distance = Math.min(distance(ball.x - targetX, ball.y, height, targetSide),
                    distance(ball.x - neighborX, ball.y, height, neighborSide));
            double gap = distance - radius;
            if (gap <= CONTACT_MARGIN) return false;
            // 次の確認までの移動距離を今のすき間以下に抑え、ふちを飛び越さないようにする。1歩の間に落ちて速くなる分も見込む。
            double speed = Math.sqrt(ball.vx * ball.vx + ball.vy * ball.vy + ball.vz * ball.vz);
            double seconds = Math.min(BallFlight.STEP,
                    (gap - CONTACT_MARGIN / 2) / (speed + BallFlight.GRAVITY * BallFlight.STEP));
            ball.prepare(seconds);
            ball.move(seconds);
        }
    }

    private static double distance(double x, double y, double z, int side) {
        // 同じHIVEの2つのCELLはq=0を挟んで対称なので、近い方の断面だけを見る。
        double q = Math.abs(side * COS_TILT * y + SIN_TILT * z);
        double h = -side * SIN_TILT * y + COS_TILT * z;
        double inner = signedEdgeDistance(x, h, OPENING);
        double outer = signedEdgeDistance(x, h, OUTSIDE);
        double rim = Math.hypot(q - MOUTH, Math.max(0, Math.max(inner, -outer)));
        double back = Math.hypot(q - BACK, Math.max(0, -inner));
        double wall = Math.hypot(inner, Math.max(0, Math.max(BACK - q, q - MOUTH)));
        return Math.min(rim, Math.min(back, wall));
    }

    private static double signedEdgeDistance(double x, double h, double[][] section) {
        double nearestSquared = Double.POSITIVE_INFINITY;
        boolean inside = true;
        for (int i = 0; i < section.length; i++) {
            double[] a = section[i], b = section[(i + 1) % section.length];
            double dx = b[0] - a[0], dh = b[1] - a[1];
            double ox = x - a[0], oh = h - a[1];
            inside &= dx * oh >= dh * ox;
            double fraction = Math.max(0, Math.min(1, (ox * dx + oh * dh) / (dx * dx + dh * dh)));
            double ex = ox - fraction * dx, eh = oh - fraction * dh;
            nearestSquared = Math.min(nearestSquared, ex * ex + eh * eh);
        }
        return (inside ? 1 : -1) * Math.sqrt(nearestSquared);
    }
}
