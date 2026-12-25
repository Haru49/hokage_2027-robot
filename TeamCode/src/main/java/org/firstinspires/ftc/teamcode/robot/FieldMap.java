package org.firstinspires.ftc.teamcode.robot;

import org.firstinspires.ftc.teamcode.biobuzz27.aim.BallisticSolver.Opening;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.CellClearance;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.AprilTagCorrection.GoalTag;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.HiveTagLayout;

/**
 * 場の寸法。原点は床の中央、+Xは観客席から見て右、+Yは奥。赤のHIVEは-X側、青は+X側。
 *
 * <p>HIVEの傾きは2つだけなので、端0 = 試合開始の傾き、端1 = 反対へ傾いた後、と呼ぶ。
 * 赤は開始時に手前(-Y)のCELL、青は奥(+Y)のCELLが上を向いている。
 */
public final class FieldMap {
    // タグの中心。HIVEの回転軸(Y=0)からの距離と高さ。上がった側と下がった側で違う。
    private static final double RAISED_Y = .333, RAISED_HEIGHT = 1.265, LOWERED_Y = .295, LOWERED_HEIGHT = .902;
    // 上を向いたCELLの口のうち、球を通したい点。
    private static final double OPENING_X = .324, OPENING_Y = .3685, OPENING_HEIGHT = 1.4965;
    // タグのX。どちらの傾きでも変わらない。
    private static final double[] TAG_X = {.159, .254, .394, .489};

    private final boolean blue;

    public FieldMap(Alliance alliance) {
        blue = alliance == Alliance.BLUE;
    }

    /** 赤の場所を渡すと、自分の色の場所にして返す。青は場の中心で180°回した場所。 */
    public Pose2d pose(double redX, double redY, double redHeadingDeg) {
        double sign = blue ? -1 : 1;
        return new Pose2d(new Point2d(sign * redX, sign * redY), Math.toRadians(redHeadingDeg + (blue ? 180 : 0)));
    }

    /** 壁の位置のように、片方の軸だけの値を自分の色の側にする。NaNはそのまま。 */
    public double axis(double redValue) {
        return blue ? -redValue : redValue;
    }

    /** 位置のリセットに使う角。赤は観客席から見て左手前（青は右奥）で、機体の前と右を壁につけて置く。 */
    public Pose2d cornerPose() {
        return pose(-1.600, -1.583, -90);
    }

    public Pose2d autoStart() {
        return pose(-1.05, -1.583, -90);
    }

    /** Autoの記録が無いままTeleOpを始めた時の、仮の位置。 */
    public Pose2d teleOpStart() {
        return pose(-.803, -1.470, 57.5);
    }

    /** 端0と端1で狙うCELLの口。 */
    public Opening opening(int end) {
        int side = raisedSide(end);
        double x = axis(-OPENING_X);
        // 相手側の傾きは観測していないため、試合開始時の向きを使う。
        return new Opening(new Point2d(x, side * OPENING_Y), OPENING_HEIGHT, 0, side * .866, .5,
                new CellClearance(x, side, -x, blue ? -1 : 1));
    }

    /** 自分のHIVEのタグ8枚を登録する。カメラごとに1つ作る。 */
    public HiveTagLayout tagLayout() {
        HiveTagLayout layout = new HiveTagLayout(RobotConstants.Camera.HIVE_HEIGHT_TOLERANCE,
                RobotConstants.Camera.HIVE_STEADY, RobotConstants.Camera.HIVE_STEADY_WINDOW);
        for (int i = 0; i < 4; i++) {
            // 赤: 奥の面が30〜33、手前の面が34〜37。青: 手前の面が38〜41、奥の面が42〜45。
            add(layout, blue ? 42 + i : 30 + i, axis(-TAG_X[blue ? 3 - i : i]), 1);
            add(layout, blue ? 38 + i : 34 + i, axis(-TAG_X[blue ? i : 3 - i]), -1);
        }
        return layout;
    }

    private void add(HiveTagLayout layout, int id, double x, int side) {
        layout.add(id, tag(x, side, raisedSide(0) == side), tag(x, side, raisedSide(1) == side));
    }

    private static GoalTag tag(double x, int side, boolean raised) {
        return new GoalTag(new Point2d(x, side * (raised ? RAISED_Y : LOWERED_Y)), raised ? RAISED_HEIGHT : LOWERED_HEIGHT);
    }

    /** 上がっているCELLの側。-1 = 手前、+1 = 奥。 */
    private int raisedSide(int end) {
        return blue == (end == 0) ? 1 : -1;
    }

    public String raisedSideName(int end) {
        return raisedSide(end) < 0 ? "手前" : "奥";
    }
}
