package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

import java.util.Objects;
import java.util.function.LongPredicate;

import com.seattlesolvers.solverslib.command.SubsystemBase;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;

/** Owns the hood, shooter and feed targets. The runtime supplies feedback and output adapters. */
public final class LauncherSubsystem extends SubsystemBase {
    public enum Ball { YELLOW, OTHER, EMPTY, UNKNOWN }
    public enum Phase { IDLE, PREPARING, FEEDING, STOP_DELAY }

    public enum FeedStatus {
        RELEASED, NO_AIM, WRONG_BALL, TURRET_UNAVAILABLE, BALL_UNCONFIRMED, HOOD_ALIGNING,
        TURRET_UNWINDING, RPM_UNAVAILABLE, HOLD_TIME, TURRET_ALIGNING, RPM_ALIGNING, FEEDING
    }

    public static final class Config {
        final double feedRpm, rpmTolerance, hoodTolerance, startError, abortError;
        final long minimumHold, stopDelay;
        private long maximumWait = Long.MAX_VALUE, overrideWait = 0;
        private double overrideMinimumRpm = 0;
        private LongPredicate wheelStillSlow = now -> false;

        /** startError and tolerances are checked once per burst. Only abortError can pause a running burst. */
        public Config(double feedRpm, double rpmTolerance, double hoodTolerance,
                      double startError, double abortError, long minimumHold, long stopDelay) {
            if (!positive(feedRpm) || !positive(rpmTolerance) || !positive(hoodTolerance)
                    || !positive(startError) || !positive(abortError) || abortError <= startError
                    || abortError >= Math.PI || minimumHold < 0 || stopDelay < 0) {
                throw new IllegalArgumentException("Invalid shooting limits or timing");
            }
            this.feedRpm = feedRpm;
            this.rpmTolerance = rpmTolerance;
            this.hoodTolerance = hoodTolerance;
            this.startError = startError;
            this.abortError = abortError;
            this.minimumHold = minimumHold;
            this.stopDelay = stopDelay;
        }

        /** After this time from the press, a shot no longer waits for hood, RPM, or a turret that cannot track. */
        public Config fireAnywayAfter(long maximumWaitNanos) {
            if (maximumWaitNanos <= 0) throw new IllegalArgumentException("Invalid maximum wait");
            maximumWait = maximumWaitNanos;
            return this;
        }

        /** The override waits for this wheel speed at most for the given time, so a ball does not jam a still wheel. */
        public Config overrideSpinUp(double minimumRpm, long longestWaitNanos) {
            if (!positive(minimumRpm) || longestWaitNanos < 0) throw new IllegalArgumentException("Invalid spin-up");
            overrideMinimumRpm = minimumRpm;
            overrideWait = longestWaitNanos;
            return this;
        }

        /** 撃っている途中で、これが true の間は給弾だけを止める。強制発射は待たない。いつまで待つかは渡す側が決める。 */
        public Config pausingFeedWhile(LongPredicate wheelStillSlow) {
            this.wheelStillSlow = Objects.requireNonNull(wheelStillSlow);
            return this;
        }

        private static boolean positive(double value) {
            return Double.isFinite(value) && value > 0;
        }
    }

    /** Targets are radians and motor-shaft RPM; null hood clears its active target. */
    public interface Output {
        void feedMotorRpm(double rpm);
        void shooterMotorRpm(double rpm);
        void hoodRadians(Double angle);
    }

    public static final class Feedback {
        public final TurretSubsystem.EncoderSample turretEncoder;
        public final double hoodRadians, shooterMotorRpm;
        public final Ball nextBall;
        /** Chassis turn rate, left positive. The turret turns the other way at the same time. */
        public final double chassisTurnRate;

        public Feedback(TurretSubsystem.EncoderSample turretEncoder, double hoodRadians, double shooterMotorRpm, Ball nextBall) {
            this(turretEncoder, hoodRadians, shooterMotorRpm, nextBall, 0);
        }

        public Feedback(TurretSubsystem.EncoderSample turretEncoder, double hoodRadians, double shooterMotorRpm,
                        Ball nextBall, double chassisTurnRate) {
            this.chassisTurnRate = chassisTurnRate;
            this.turretEncoder = turretEncoder;
            this.hoodRadians = hoodRadians;
            this.shooterMotorRpm = shooterMotorRpm;
            this.nextBall = nextBall;
        }
    }

    private final Config config;
    private final TurretSubsystem turret;
    private final Output output;
    private Phase phase = Phase.IDLE;
    private FeedStatus feedStatus = FeedStatus.RELEASED;
    private TurretSubsystem.Tracking tracking;
    private Long lastUpdate;
    private AimSolver.Solution lastAim;
    private long pressedAt, releasedAt;

    /** Null configuration leaves all outputs disabled. */
    public LauncherSubsystem(Config config, TurretSubsystem turret, Output output) {
        this.config = config;
        this.turret = Objects.requireNonNull(turret);
        this.output = Objects.requireNonNull(output);
    }

    public void update(long now, boolean held, AimSolver.Solution aim, Feedback sample) {
        update(now, held, false, aim, sample);
    }

    /** Spins the wheel and aims without feeding, so that a shot soon after does not wait for them. */
    public void prepare(long now, AimSolver.Solution aim, Feedback sample) {
        if (config == null || aim == null || aim.status != AimSolver.Status.READY || sample == null) return;
        if (phase != Phase.PREPARING) pressedAt = now;
        phase = Phase.PREPARING;
        lastUpdate = now;
        lastAim = aim;
        output.feedMotorRpm(0);
        aimAt(now, aim, sample);
    }

    /** 撃っていない間の追尾。タレットだけを狙いに向け続け、シューターと給弾は止めておく。 */
    public void follow(long now, AimSolver.Solution aim, Feedback sample) {
        if (config == null || (lastUpdate != null && now < lastUpdate)) {
            stop();
            return;
        }
        lastUpdate = now;
        stopFeedThenWheel(now);
        if (aim == null || aim.status != AimSolver.Status.READY || sample == null) {
            turret.stop();
            tracking = null;
        } else {
            tracking = turret.track(now, sample.turretEncoder, aim.bearingRadians, -sample.chassisTurnRate);
        }
    }

    private void aimAt(long now, AimSolver.Solution aim, Feedback sample) {
        output.hoodRadians(aim.hoodRadians);
        output.shooterMotorRpm(aim.motorRpm);
        tracking = turret.track(now, sample.turretEncoder, aim.bearingRadians, -sample.chassisTurnRate);
    }

    /**
     * Readiness is checked before a burst starts. Once feeding, it continues until release, except for
     * a large aim error, a turret unwind or a ball known to be the wrong color, and then resumes by itself.
     * The operator override skips the readiness checks while held.
     */
    public void update(long now, boolean held, boolean override, AimSolver.Solution aim, Feedback sample) {
        if (config == null || (lastUpdate != null && now < lastUpdate)) {
            stop();
            return;
        }
        lastUpdate = now;
        if (!held) {
            release(now);
            return;
        }
        if (phase == Phase.IDLE || phase == Phase.STOP_DELAY) {
            pressedAt = now;
            phase = Phase.PREPARING;
        }
        boolean ready = aim != null && aim.status == AimSolver.Status.READY;
        if (ready) lastAim = aim;
        else aim = lastAim;
        // A lost aim keeps the wheel spinning at its last target, so the next shot does not wait for spin-up.
        if (aim == null || sample == null) {
            feedStatus = FeedStatus.NO_AIM;
            turret.stop();
            tracking = null;
            feed(false);
            return;
        }
        if (ready) {
            aimAt(now, aim, sample);
        } else {
            output.hoodRadians(aim.hoodRadians);
            output.shooterMotorRpm(aim.motorRpm);
            turret.stop();
            tracking = null;
        }

        double turretError = tracking == null || !tracking.hasTarget() ? Double.NaN : Math.abs(tracking.errorRadians);
        boolean feeding = phase == Phase.FEEDING;
        boolean waitedEnough = now - pressedAt >= config.maximumWait;
        boolean wheelTooSlow = !(sample.shooterMotorRpm >= config.overrideMinimumRpm)
                && now - pressedAt < config.overrideWait;
        if (feeding && !override && config.wheelStillSlow.test(now)) {
            // 段階はFEEDINGのまま。戻ったら、撃ち始めの条件を見直さずに続きを送る。
            output.feedMotorRpm(0);
            feedStatus = FeedStatus.RPM_ALIGNING;
            return;
        }
        FeedStatus wait = sample.nextBall == Ball.OTHER ? FeedStatus.WRONG_BALL
                : override ? (wheelTooSlow && !feeding ? FeedStatus.RPM_ALIGNING : null)
                : !ready ? FeedStatus.NO_AIM
                : !tracking.hasTarget() ? (waitedEnough ? null : FeedStatus.TURRET_UNAVAILABLE)
                : tracking.status == TurretSubsystem.Status.UNWINDING ? FeedStatus.TURRET_UNWINDING
                : feeding ? (turretError > config.abortError + 1e-12 ? FeedStatus.TURRET_ALIGNING : null)
                : waitedEnough && turretError <= config.abortError ? null
                : startCheck(now, aim, sample, turretError);
        feed(wait == null);
        feedStatus = wait == null ? FeedStatus.FEEDING : wait;
    }

    private FeedStatus startCheck(long now, AimSolver.Solution aim, Feedback sample, double turretError) {
        return sample.nextBall == Ball.EMPTY || sample.nextBall == null ? FeedStatus.BALL_UNCONFIRMED
                : !Double.isFinite(sample.shooterMotorRpm) ? FeedStatus.RPM_UNAVAILABLE
                : !(Math.abs(sample.hoodRadians - aim.hoodRadians) <= config.hoodTolerance) ? FeedStatus.HOOD_ALIGNING
                : now - pressedAt < config.minimumHold ? FeedStatus.HOLD_TIME
                : !(turretError <= config.startError + 1e-12) ? FeedStatus.TURRET_ALIGNING
                : !(Math.abs(aim.motorRpm - sample.shooterMotorRpm) <= config.rpmTolerance) ? FeedStatus.RPM_ALIGNING
                : null;
    }

    private void feed(boolean run) {
        phase = run ? Phase.FEEDING : Phase.PREPARING;
        output.feedMotorRpm(run ? config.feedRpm : 0);
    }

    private void release(long now) {
        turret.stop();
        tracking = null;
        stopFeedThenWheel(now);
    }

    private void stopFeedThenWheel(long now) {
        feedStatus = FeedStatus.RELEASED;
        output.feedMotorRpm(0);
        output.hoodRadians(null);
        if (phase != Phase.IDLE && phase != Phase.STOP_DELAY) {
            releasedAt = now;
            phase = Phase.STOP_DELAY;
        }
        if (phase == Phase.IDLE || now - releasedAt >= config.stopDelay) {
            output.shooterMotorRpm(0);
            phase = Phase.IDLE;
            lastAim = null;
        }
    }

    /** 給弾とシューターをすぐ止める。タレットは追尾を続ける。 */
    public void stopShooting() {
        feedStatus = FeedStatus.RELEASED;
        phase = Phase.IDLE;
        lastAim = null;
        output.feedMotorRpm(0);
        output.shooterMotorRpm(0);
        output.hoodRadians(null);
    }

    /** Immediate stop for interruption, disable or session end. */
    public void stop() {
        feedStatus = FeedStatus.RELEASED;
        phase = Phase.IDLE;
        lastUpdate = null;
        lastAim = null;
        tracking = null;
        RuntimeException failure = stopOutput(() -> output.feedMotorRpm(0), null);
        failure = stopOutput(() -> output.shooterMotorRpm(0), failure);
        failure = stopOutput(turret::stop, failure);
        failure = stopOutput(() -> output.hoodRadians(null), failure);
        if (failure != null) throw failure;
    }

    private static RuntimeException stopOutput(Runnable output, RuntimeException prior) {
        try {
            output.run();
        } catch (RuntimeException failure) {
            if (prior == null) return failure;
            if (prior != failure) prior.addSuppressed(failure);
        }
        return prior;
    }

    public FeedStatus feedStatus() {
        return feedStatus;
    }

    public Phase phase() {
        return phase;
    }

    public TurretSubsystem.Tracking tracking() {
        return tracking;
    }

    public TurretSubsystem turret() {
        return turret;
    }
}
