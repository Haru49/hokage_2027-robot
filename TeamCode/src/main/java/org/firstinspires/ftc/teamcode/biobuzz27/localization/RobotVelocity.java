package org.firstinspires.ftc.teamcode.biobuzz27.localization;

import java.util.ArrayDeque;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/**
 * 機体の速度。直近4回の走行距離の変化から求める。
 * タグや壁で直した位置を使うと、直した瞬間に動いたことになるので、直す前の値(odometryPose)を渡す。
 */
public final class RobotVelocity {
    private static final int SAMPLES = 4;
    private final ArrayDeque<Long> times = new ArrayDeque<>();
    private final ArrayDeque<Pose2d> poses = new ArrayDeque<>();

    public void add(long timeNanos, Pose2d odometry) {
        times.addLast(timeNanos);
        poses.addLast(odometry);
        if (times.size() > SAMPLES) {
            times.removeFirst();
            poses.removeFirst();
        }
    }

    /** 位置が途切れた時や決め直した時。速度は0になる。 */
    public void clear() {
        times.clear();
        poses.clear();
    }

    /** 場の+X方向 [m/s]。 */
    public double x() {
        return perSecond(times.size() < 2 ? 0 : poses.getLast().position.xMeters - poses.getFirst().position.xMeters);
    }

    /** 場の+Y方向 [m/s]。 */
    public double y() {
        return perSecond(times.size() < 2 ? 0 : poses.getLast().position.yMeters - poses.getFirst().position.yMeters);
    }

    /** 左回りが正 [rad/s]。 */
    public double turn() {
        return perSecond(times.size() < 2 ? 0 : Math.IEEEremainder(
                poses.getLast().headingRadians - poses.getFirst().headingRadians, 2 * Math.PI));
    }

    private double perSecond(double change) {
        long time = times.size() < 2 ? 0 : times.getLast() - times.getFirst();
        return time <= 0 ? 0 : change / (time / 1e9);
    }
}
