package org.firstinspires.ftc.teamcode.biobuzz27.drive;

/**
 * スティックの値を、走行の指令(-1〜1)に整える。
 * 小さな傾きは0にし、増やす時は少しずつ、離した時と反対に倒した時はすぐ0にする。
 */
public final class DriveStick {
    private final double deadband, slowFactor, moveRamp, turnRamp;
    private double forward, right, turn;
    private long last;

    /** ramp は1秒あたりに増やせる量。 */
    public DriveStick(double deadband, double slowFactor, double moveRamp, double turnRamp) {
        this.deadband = deadband;
        this.slowFactor = slowFactor;
        this.moveRamp = moveRamp;
        this.turnRamp = turnRamp;
    }

    /** 操縦者から見て奥、右、左回りが正の生の値を渡す。1周に1回呼ぶ。 */
    public void update(long now, double rawForward, double rawRight, double rawLeftTurn, boolean slow) {
        // 周期が乱れても、1回で大きく加速しない。
        double seconds = Math.max(0, Math.min(.1, (now - last) / 1e9));
        last = now;
        double limit = slow ? slowFactor : 1;
        forward = ramp(forward, rawForward, limit, moveRamp * seconds);
        right = ramp(right, rawRight, limit, moveRamp * seconds);
        turn = ramp(turn, rawLeftTurn, limit, turnRamp * seconds);
    }

    private double ramp(double previous, double stick, double limit, double step) {
        if (!(Math.abs(stick) >= deadband) || previous * stick < 0) return 0;
        double current = Math.max(-limit, Math.min(limit, previous));
        double target = Math.max(-1, Math.min(1, stick)) * limit;
        return current + Math.max(-step, Math.min(step, target - current));
    }

    public double right() {
        return right;
    }

    public double forward() {
        return forward;
    }

    public double turn() {
        return turn;
    }
}
