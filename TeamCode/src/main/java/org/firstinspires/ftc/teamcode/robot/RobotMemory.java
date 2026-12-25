package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;

/**
 * AutoからTeleOpへ渡す値。Robot Controllerアプリが動いている間だけ残る。
 * 位置とHIVEの傾きは、同じ色で3分以内の時だけ使う（前の試合の位置を使わないため）。
 */
final class RobotMemory {
    private static final long VALID_FOR = 180_000 * RobotConstants.MS;

    private static Alliance alliance;
    private static Pose2d pose;
    private static int hiveEnd;
    private static long savedAt;
    /** タレットの正面。エンコーダーが数え続けている限り使えるので、時間では消さない。 */
    static TurretSubsystem.Reference turretFront;
    static double turretTicks;
    /** 最後に正面と決めた時のカウント。次に決めた時と比べて、ずれを知らせる。試合が変わっても残す。 */
    static double lastFrontTicks = Double.NaN;

    private RobotMemory() {
    }

    static void save(Alliance ofAlliance, Pose2d ofPose, int ofHiveEnd) {
        alliance = ofAlliance;
        pose = ofPose;
        hiveEnd = ofHiveEnd;
        savedAt = System.nanoTime();
    }

    static void clear() {
        pose = null;
        turretFront = null;
    }

    static boolean usableFor(Alliance wanted) {
        return pose != null && alliance == wanted && System.nanoTime() - savedAt < VALID_FOR;
    }

    static Pose2d pose() {
        return pose;
    }

    static int hiveEnd() {
        return hiveEnd;
    }
}
