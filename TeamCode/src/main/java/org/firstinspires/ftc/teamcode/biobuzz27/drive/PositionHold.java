package org.firstinspires.ftc.teamcode.biobuzz27.drive;

import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/**
 * 撃つボタンを押している間、押されても元の位置と向きへ戻る。
 *
 * <pre>
 * 押した → 止まった所を目標にする → ずれたら、ずれに比例した速さで戻る
 * スティックを動かした → 保持をやめて操縦だけ → 離して止まったら、そこを新しい目標にする
 * ボタンを離した、位置が届かない → 保持しない（スティックの操縦はいつも通り）
 * </pre>
 * 位置はタグで直す前の走行距離(odometryPose)で比べる。タグで位置が直った時に、機体が動き出さないようにするため。
 * ただしPinpointが数え直した時は、それまでの補正が走行距離に入って値が変わる。その周に今の場所を新しい目標にする。
 * どれだけの速さで動くかを決めるだけで、実際に動かすのは FieldDriveCommand。
 */
public final class PositionHold {
    // 操縦をやめた後、これより遅くなるか SETTLE がたったら、止まったとみなして目標を決める。
    private static final double STOPPED_MPS = .08, STOPPED_RAD_PER_S = .15;
    private static final long SETTLE = 400_000_000L;
    // 1周でこれより動いた時[m]は、押されたのではなく位置の値が飛んだ。今の値を新しい目標にする。
    private static final double JUMP_M = .3;

    private final double gain, deadband, maxSpeed, giveUp;
    private final double turnGain, turnDeadband, maxTurn;

    private boolean active;
    private long movingUntil, turningUntil; // 動いている間は目標を決めない。その期限
    private boolean waitingPlace, waitingHeading;
    private Pose2d place;                   // 保持する場所。まだ決めていなければ null
    private Pose2d last;                    // 1周前の位置
    private int lastRestarts;               // 1周前の、位置を数え直した回数
    private double heading = Double.NaN;    // 保持する向き[rad]
    private double x, y, turn, error;

    /**
     * @param gain         1 m ずれた時に戻る速さ[m/s]
     * @param deadband     これより小さいずれ[m]では動かない
     * @param maxSpeed     戻る速さの上限[m/s]
     * @param giveUp       これより大きくずれたら[m]、戻らずに今の場所を新しい目標にする
     * @param turnGain     1 rad ずれた時に回る速さ[rad/s]
     * @param turnDeadband これより小さい向きのずれ[rad]では回らない
     * @param maxTurn      回る速さの上限[rad/s]
     */
    public PositionHold(double gain, double deadband, double maxSpeed, double giveUp,
                        double turnGain, double turnDeadband, double maxTurn) {
        this.gain = gain;
        this.deadband = deadband;
        this.maxSpeed = maxSpeed;
        this.giveUp = giveUp;
        this.turnGain = turnGain;
        this.turnDeadband = turnDeadband;
        this.maxTurn = maxTurn;
    }

    /**
     * 1周に1回呼ぶ。
     *
     * @param wanted     撃つボタンを押していて、スティックは動かしていない
     * @param odometry   タグで直す前の位置。届いていなければ null
     * @param restarts   位置を数え直した回数（PoseEstimator.odometryRestarts）。変わったら目標を決め直す
     * @param speed      今の速さ[m/s]
     * @param turnSpeed  今の回る速さ[rad/s]
     * @param aimTurning 照準のために車体を回している間。向きは照準に任せ、場所だけ保持する
     */
    public void update(long now, boolean wanted, Pose2d odometry, int restarts,
                       double speed, double turnSpeed, boolean aimTurning) {
        x = y = turn = error = 0;
        if (!wanted || odometry == null) {
            active = false;
            return;
        }
        if (!active || restarts != lastRestarts || Math.hypot(odometry.position.xMeters - last.position.xMeters,
                odometry.position.yMeters - last.position.yMeters) > JUMP_M) {
            active = true;
            forgetPlace(now);
            forgetHeading(now);
        }
        last = odometry;
        lastRestarts = restarts;
        if (aimTurning) forgetHeading(now);

        if (waitingPlace && (speed <= STOPPED_MPS || now >= movingUntil)) {
            waitingPlace = false;
            place = odometry;
        }
        if (waitingHeading && !aimTurning && (Math.abs(turnSpeed) <= STOPPED_RAD_PER_S || now >= turningUntil)) {
            waitingHeading = false;
            heading = odometry.headingRadians;
        }

        if (!waitingPlace) {
            double dx = place.position.xMeters - odometry.position.xMeters;
            double dy = place.position.yMeters - odometry.position.yMeters;
            error = Math.hypot(dx, dy);
            if (error > giveUp) {
                place = odometry;
                error = 0;
            } else if (error > deadband) {
                // 不感帯の端で0から始まるので、端の近くで動いたり止まったりをくり返さない。
                double back = Math.min(maxSpeed, gain * (error - deadband));
                x = back * dx / error;
                y = back * dy / error;
            }
        }
        if (!waitingHeading) {
            double left = Math.IEEEremainder(heading - odometry.headingRadians, 2 * Math.PI);
            turn = Math.copySign(Math.min(maxTurn, turnGain * Math.max(0, Math.abs(left) - turnDeadband)), left);
        }
    }

    private void forgetPlace(long now) {
        waitingPlace = true;
        movingUntil = now + SETTLE;
    }

    private void forgetHeading(long now) {
        waitingHeading = true;
        turningUntil = now + SETTLE;
    }

    /** 保持している間。目標を決める前の、止まるのを待つ間も true。 */
    public boolean active() {
        return active;
    }

    /** 戻る速さ。場の+X、+Y方向[m/s]と、左回り[rad/s]。 */
    public double x() {
        return x;
    }

    public double y() {
        return y;
    }

    public double turn() {
        return turn;
    }

    /** 目標の場所からのずれ[m]。 */
    public double error() {
        return error;
    }
}
