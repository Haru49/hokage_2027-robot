package org.firstinspires.ftc.teamcode.biobuzz27.aim;

import java.util.Objects;

import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver.ShotReason;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Point2d;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;

/**
 * Calculates hood and motor speed from distance and direction. Gravity and air drag are in BallFlight.
 * There are no registered regions: every fresh pose gives a READY solution. When no setting is expected
 * to enter the opening, the closest one is returned with expectedToEnter=false for the driver display.
 */
public final class BallisticSolver {
    /** Release geometry relative to the turret axis, in meters and radians. Speed is proportional to motor RPM. */
    public static final class Launcher {
        final double hoodForward, hoodHeight, releaseForward, releaseUp, elevation, metersPerSecondPerRpm;
        final double maximumHood, minimumRpm, maximumRpm;
        final BallFlight flight;

        public Launcher(double hoodForward, double hoodHeight, double releaseForward, double releaseUp,
                        double elevation, double metersPerSecondPerRpm, double maximumHood,
                        double minimumRpm, double maximumRpm, BallFlight flight) {
            double[] all = {hoodForward, hoodHeight, releaseForward, releaseUp, elevation};
            for (double value : all) if (!Double.isFinite(value)) throw new IllegalArgumentException("Invalid release");
            if (!(metersPerSecondPerRpm > 0) || !(maximumHood > 0 && maximumHood < elevation)
                    || !(elevation < Math.PI / 2) || !(minimumRpm > 0 && minimumRpm < maximumRpm)
                    || Double.isInfinite(maximumRpm) || Double.isInfinite(metersPerSecondPerRpm)) {
                throw new IllegalArgumentException("Invalid launcher limits");
            }
            this.hoodForward = hoodForward;
            this.hoodHeight = hoodHeight;
            this.releaseForward = releaseForward;
            this.releaseUp = releaseUp;
            this.elevation = elevation;
            this.metersPerSecondPerRpm = metersPerSecondPerRpm;
            this.maximumHood = maximumHood;
            this.minimumRpm = minimumRpm;
            this.maximumRpm = maximumRpm;
            this.flight = Objects.requireNonNull(flight);
        }
    }

    /** Center of the opening and its outward unit normal (field X, field Y, up). */
    public static final class Opening {
        public final Point2d center;
        final double height, normalX, normalY, normalUp;
        final CellClearance cellClearance;

        public Opening(Point2d center, double height, double normalX, double normalY, double normalUp) {
            this(center, height, normalX, normalY, normalUp, null);
        }

        public Opening(Point2d center, double height, double normalX, double normalY, double normalUp,
                       CellClearance cellClearance) {
            this.center = Objects.requireNonNull(center);
            double length = Math.sqrt(normalX * normalX + normalY * normalY + normalUp * normalUp);
            if (!Double.isFinite(height) || !(length > 0) || Double.isInfinite(length)) {
                throw new IllegalArgumentException("Invalid opening");
            }
            this.height = height;
            this.normalX = normalX / length;
            this.normalY = normalY / length;
            this.normalUp = normalUp / length;
            this.cellClearance = cellClearance;
        }
    }

    private static final double HOOD_STEP = Math.toRadians(.5);
    static final double NEAR_AXIS_BLEND_METERS = .01;
    // 発射口や口よりこれだけ下[m]へ落ちた球は、もう床の下なので計算をやめる。
    private static final double TOO_LOW = -3;
    // Assumed tracking errors used to rank settings, not a claim about the real mechanism.
    private static final double HOOD_ERROR = Math.toRadians(.5), SPEED_ERROR = .015;

    private final Pose2d turretOriginInRobot;
    private final long maxPoseAgeNanos;
    private final Launcher launcher;
    private final double usableHalfHeight, minimumEntry;
    private final BallFlight.Ball ball; // 計算の途中の球。毎回作り直さず、使い回す
    // これより速い回転数は、ほかに入る角度が無い時だけ使う。
    private double easyRpm = Double.POSITIVE_INFINITY;
    // 1%（約60 rpm）超えるごとに、狙いのずれ3 cm分だけ不利に数える。
    private static final double OVER_EASY_WEIGHT = 3;

    /** usableHalfHeight is the opening half height left after the ball radius. minimumEntry is the inward cosine. */
    public BallisticSolver(Pose2d turretOriginInRobot, long maxPoseAgeNanos, Launcher launcher,
                           double usableHalfHeight, double minimumEntry) {
        if (maxPoseAgeNanos <= 0 || !(usableHalfHeight > 0) || !(minimumEntry > 0 && minimumEntry < 1)) {
            throw new IllegalArgumentException("Invalid ballistic limits");
        }
        this.turretOriginInRobot = Objects.requireNonNull(turretOriginInRobot);
        this.maxPoseAgeNanos = maxPoseAgeNanos;
        this.launcher = Objects.requireNonNull(launcher);
        this.usableHalfHeight = usableHalfHeight;
        this.minimumEntry = minimumEntry;
        ball = new BallFlight.Ball(launcher.flight);
    }

    /**
     * ふだん使う回転数の上限。電池が弱くても余裕を持って保てる回転数を、撃っていない間に毎周渡す。
     * 入る角度があれば、ほぼ必ずこれ以下から選ぶ。無ければ、超える分が一番少ない角度を選ぶ（撃つのはやめない）。
     */
    public void preferBelow(double easyRpm) {
        this.easyRpm = easyRpm;
    }

    /** Velocity is the robot velocity in the field frame, used to lead a shot while driving. */
    public AimSolver.Solution solve(long now, Pose2d pose, Long poseTime, Opening opening, double velocityX, double velocityY) {
        if (pose == null || poseTime == null || now - poseTime < 0 || now - poseTime > maxPoseAgeNanos) {
            return failure(AimSolver.Status.NO_FRESH_POSE);
        }
        if (opening == null) return failure(AimSolver.Status.NO_TRUSTED_TARGET);
        Pose2d turret = CoordinateTransform.robotToField(pose, turretOriginInRobot);
        double x = opening.center.xMeters - turret.position.xMeters;
        double y = opening.center.yMeters - turret.position.yMeters;
        if (!Double.isFinite(velocityX) || !Double.isFinite(velocityY)) velocityX = velocityY = 0;
        Shot shot = choose(opening, x, y);
        // The ball keeps the robot velocity. Aim at the opening shifted back by that drift.
        if (shot != null && (velocityX != 0 || velocityY != 0)) shot = chooseMoving(opening, x, y, velocityX, velocityY);
        if (shot == null) return failure(AimSolver.Status.INVALID_GEOMETRY);
        if (opening.cellClearance != null && shot.reason == ShotReason.SOLUTION
                && !clears(opening, turret.position, shot, velocityX, velocityY)) {
            Shot alternative = clearAlternative(opening, turret.position, x, y, velocityX, velocityY);
            if (alternative == null) shot.reason = ShotReason.CELL_CLEARANCE;
            else shot = alternative;
        }
        double distance = Math.hypot(x, y);
        boolean directlyBelow = distance < 1e-9;
        double bearing = directlyBelow ? Double.NaN : Math.atan2(shot.y, shot.x) - turret.headingRadians;
        double hood = shot.hood;
        // 真下付近ではわずかな位置差で暫定の候補角が変わる。0°から1 cmまで滑らかにつなぐ。
        if (directlyBelow || (shot.reason == ShotReason.TOO_CLOSE && distance < NEAR_AXIS_BLEND_METERS)) {
            double fraction = directlyBelow ? 0 : distance / NEAR_AXIS_BLEND_METERS;
            hood *= fraction * fraction * (3 - 2 * fraction);
        }
        return new AimSolver.Solution(AimSolver.Status.READY, Math.atan2(Math.sin(bearing), Math.cos(bearing)),
                distance, hood, shot.rpm, directlyBelow ? ShotReason.DIRECTLY_BELOW : shot.reason, true);
    }

    private static final class Shot {
        double x, y, hood, rpm, time, score;
        ShotReason reason;
    }

    // 弾道がCELLに触れる場合は、従来の条件を満たして通れる別の角度を探す。
    private Shot clearAlternative(Opening opening, Point2d origin, double x, double y, double vx, double vy) {
        Shot best = null;
        int steps = (int) Math.floor(launcher.maximumHood / HOOD_STEP + 1e-9);
        for (int i = 0; i <= steps; i++) {
            Shot candidate = atDirection(opening, x, y, i * HOOD_STEP);
            if (vx != 0 || vy != 0) candidate = lead(opening, x, y, vx, vy, candidate);
            if (candidate.reason == ShotReason.SOLUTION && (best == null || candidate.score > best.score)
                    && clears(opening, origin, candidate, vx, vy)) best = candidate;
        }
        return best;
    }

    /**
     * 走りながら撃つ時の、一番よいフードの角度。流される距離は飛ぶ時間で決まり、飛ぶ時間は角度で変わる。
     * そこで、角度ごとに流される分を合わせてから比べる。止まっている時の角度のままだと、別の角度なら入る所を見落とす。
     */
    private Shot chooseMoving(Opening opening, double x, double y, double vx, double vy) {
        Shot best = null;
        int steps = (int) Math.floor(launcher.maximumHood / HOOD_STEP + 1e-9);
        for (int i = 0; i <= steps; i++) {
            Shot shot = lead(opening, x, y, vx, vy, atDirection(opening, x, y, i * HOOD_STEP));
            if (best == null || shot.score > best.score) best = shot;
        }
        return lead(opening, x, y, vx, vy, best); // 選んだ角度だけ、もう少し細かく合わせる
    }

    /** フードの角度は変えずに、機体の速さで流される分だけ手前を狙う。 */
    private Shot lead(Opening opening, double x, double y, double vx, double vy, Shot shot) {
        for (int i = 0; i < 4; i++) {
            shot = atDirection(opening, x - vx * shot.time, y - vy * shot.time, shot.hood);
        }
        return shot;
    }

    private Shot atDirection(Opening opening, double x, double y, double hood) {
        double distance = Math.hypot(x, y);
        double along = distance < 1e-9 ? 1 : (opening.normalX * x + opening.normalY * y) / distance;
        Shot shot = at(opening, distance, along, hood);
        shot.x = x;
        shot.y = y;
        return shot;
    }

    private boolean clears(Opening opening, Point2d origin, Shot shot, double vx, double vy) {
        double distance = Math.hypot(shot.x, shot.y);
        double ux = shot.x / distance, uy = shot.y / distance;
        double forward = releaseForward(shot.hood);
        double speed = shot.rpm * launcher.metersPerSecondPerRpm;
        double elevation = launcher.elevation - shot.hood;
        double horizontal = speed * Math.cos(elevation);
        ball.start(origin.xMeters + forward * ux, origin.yMeters + forward * uy, releaseHeight(shot.hood),
                horizontal * ux + vx, horizontal * uy + vy, speed * Math.sin(elevation));
        return opening.cellClearance.clears(ball, launcher.flight.radius);
    }

    private Shot choose(Opening opening, double x, double y) {
        double distance = Math.hypot(x, y);
        if (!Double.isFinite(distance)) return null;
        double along = distance < 1e-9 ? 1 : (opening.normalX * x + opening.normalY * y) / distance;
        Shot best = null;
        int steps = (int) Math.floor(launcher.maximumHood / HOOD_STEP + 1e-9);
        for (int i = 0; i <= steps; i++) {
            Shot shot = at(opening, distance, along, i * HOOD_STEP);
            if (best == null || shot.score > best.score) best = shot;
        }
        best.x = x;
        best.y = y;
        return best;
    }

    /** One hood angle, with the speed that passes through the center when the motor allows it. */
    private Shot at(Opening opening, double distance, double along, double hood) {
        double forward = releaseForward(hood), height = releaseHeight(hood);
        double angle = launcher.elevation - hood, range = distance - forward, rise = opening.height - height;
        double drop = range * Math.tan(angle) - rise;
        Shot shot = new Shot();
        shot.hood = hood;
        double rpm = range > 0 && drop > 0
                ? speedThrough(range, drop, angle) / launcher.metersPerSecondPerRpm : launcher.maximumRpm;
        shot.rpm = Math.max(launcher.minimumRpm, Math.min(launcher.maximumRpm, rpm));
        double speed = shot.rpm * launcher.metersPerSecondPerRpm;
        double level = speed * Math.cos(angle);
        // 機体の速さで球が流される距離 = 機体の速さ × この時間。空気抵抗は前と横の速さを同じ割合で減らすので、
        // 実際に飛ぶ時間ではなく「抵抗が無い時の時間」を掛けると、流される距離が合う。
        shot.time = range > 0 ? range / level : 0;
        if (range > 0) flyTo(range, angle, speed);
        else ball.start(0, 0, 0, level, 0, speed * Math.sin(angle));
        double entry = -(along * ball.vx + opening.normalUp * ball.vz) / Math.hypot(ball.vx, ball.vz);
        double limited = Math.abs(shot.rpm - rpm) / launcher.maximumRpm;
        double miss = Math.max(Math.max(offset(opening, distance, along, hood + HOOD_ERROR, speed),
                        offset(opening, distance, along, hood - HOOD_ERROR, speed)),
                Math.max(offset(opening, distance, along, hood, speed * (1 + SPEED_ERROR)),
                        offset(opening, distance, along, hood, speed * (1 - SPEED_ERROR))));
        shot.reason = range <= 0 || drop <= 0 ? ShotReason.TOO_CLOSE
                : rpm > launcher.maximumRpm ? ShotReason.ABOVE_MAX_RPM
                : rpm < launcher.minimumRpm ? ShotReason.BELOW_MIN_RPM
                : entry < minimumEntry ? ShotReason.ENTRY_ANGLE
                : miss > usableHalfHeight ? ShotReason.OPENING_MARGIN : ShotReason.SOLUTION;
        shot.score = (shot.reason == ShotReason.SOLUTION ? 10 : 0) - Math.min(1, miss)
                + .06 * Math.min(.6, entry) - limited
                - OVER_EASY_WEIGHT * Math.max(0, shot.rpm - easyRpm) / launcher.maximumRpm;
        return shot;
    }

    /**
     * この発射角で、range[m]先の口の中心を通る球の速さ[m/s]。
     * 「まっすぐ飛んだ場合より、どれだけ下がるか」を drop にそろえる。下がる量は速さの2乗にほぼ反比例するので、
     * 抵抗なしの式から始めて比で直すと、2〜3回で合う。抵抗が0なら最初の式のまま変わらない。
     */
    private double speedThrough(double range, double drop, double angle) {
        double speed = Math.sqrt(BallFlight.GRAVITY * range * range / (2 * drop)) / Math.cos(angle);
        // 抵抗が無くても上限より速いなら、抵抗を入れても撃てないことは変わらない。
        if (launcher.flight.dragPerMeter == 0 || speed > launcher.maximumRpm * launcher.metersPerSecondPerRpm) return speed;
        for (int i = 0; i < 4; i++) {
            double fall = range * Math.tan(angle) - flyTo(range, angle, speed);
            double ratio = Math.sqrt(fall / drop);
            speed *= ratio;
            if (Math.abs(ratio - 1) < 1e-5) break;
        }
        return speed;
    }

    /** 発射口から飛ばし、range[m]先での高さ[m]（発射口から）を返す。その時の速さは ball に残る。 */
    private double flyTo(double range, double angle, double speed) {
        ball.start(0, 0, 0, speed * Math.cos(angle), 0, speed * Math.sin(angle));
        while (true) {
            ball.prepare(BallFlight.STEP);
            // この1歩の途中で着くなら、着く所まで進めて終わる。
            double left = timeToZero(ball.x - range, ball.vx, ball.ax);
            if (left <= BallFlight.STEP) {
                ball.move(left);
                return ball.z;
            }
            ball.move(BallFlight.STEP);
            if (ball.z < TOO_LOW) return ball.z; // 遅すぎて、そこまで届かない
        }
    }

    /** 位置 c、速さ b、加速度 a の時、位置が0になる時刻のうち、早い方。ならない時は無限大。 */
    private static double timeToZero(double c, double b, double a) {
        double root = b * b - 2 * a * c;
        double time = root < 0 ? Double.NaN : -2 * c / (b + Math.copySign(Math.sqrt(root), b));
        return time >= 0 ? time : Double.POSITIVE_INFINITY;
    }

    private double releaseForward(double hood) {
        return launcher.hoodForward + launcher.releaseForward * Math.cos(hood) + launcher.releaseUp * Math.sin(hood);
    }

    private double releaseHeight(double hood) {
        return launcher.hoodHeight - launcher.releaseForward * Math.sin(hood) + launcher.releaseUp * Math.cos(hood);
    }

    /** 口の面を外から内へ通る所が、口の中心から何mずれるか。面を通らずに落ちる時は無限大。 */
    private double offset(Opening opening, double distance, double along, double hood, double speed) {
        double angle = launcher.elevation - hood;
        // 口の中心から見た場所で進める。
        ball.start(releaseForward(hood) - distance, 0, releaseHeight(hood) - opening.height,
                speed * Math.cos(angle), 0, speed * Math.sin(angle));
        while (true) {
            // outside が正の間は、口の面より外にいる。
            double outside = along * ball.x + opening.normalUp * ball.z;
            double leaving = along * ball.vx + opening.normalUp * ball.vz;
            if (outside <= 0 && leaving <= 0) return Double.POSITIVE_INFINITY;
            ball.prepare(BallFlight.STEP);
            double turning = along * ball.ax + opening.normalUp * ball.az;
            // 二次式の2つの答えのうち、外から内へ通る方（後の方）。
            double root = leaving * leaving - 2 * turning * outside;
            double crossing = turning < 0 ? (-leaving - Math.sqrt(root)) / turning : timeToZero(outside, leaving, turning);
            if (crossing <= BallFlight.STEP) {
                ball.move(crossing);
                return Math.hypot(ball.x, ball.z);
            }
            ball.move(BallFlight.STEP);
            if (ball.z < TOO_LOW) return Double.POSITIVE_INFINITY;
        }
    }

    private static AimSolver.Solution failure(AimSolver.Status status) {
        return new AimSolver.Solution(status, Double.NaN, Double.NaN, Double.NaN, Double.NaN);
    }
}
