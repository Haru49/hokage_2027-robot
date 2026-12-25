package org.firstinspires.ftc.teamcode.biobuzz27.turret;

import java.util.Objects;
import java.util.function.DoubleConsumer;

import com.seattlesolvers.solverslib.command.SubsystemBase;

/** Relative encoder origin and bounded position tracking. Positive radians turn left. */
public final class TurretSubsystem extends SubsystemBase {
    private static final double TURN = 2 * Math.PI;
    private static final double ANGLE_EPSILON = 1e-12;
    // Movement that proves a stalled encoder works again. Another team's value; measure on the robot.
    private static final double STALL_RELEASE = Math.toRadians(5);
    // Below this speed friction alone can hold the turret, so it is not judged as a stall.
    private static final double STALL_MINIMUM_RATE = Math.toRadians(15);
    // A stalled turret rests this long and then tries again by itself.
    private static final long STALL_RETRY = 500_000_000L;
    // Measured and calculated encoder scale may differ by this ratio. A wrong gearbox (4:1 for 5:1) differs by 31%.
    private static final double SCALE_TOLERANCE = .05;

    public enum Status { DISABLED, INVALID_ENCODER, ENCODER_STALE, ENCODER_STALL, REFERENCE_LOST,
        OUTSIDE_VERIFIED_TRAVEL, OUTSIDE_LIMITS, RECOVERING, NO_TARGET, OUT_OF_REACH, TRACKING, UNWINDING, ALIGNED }

    public static final class Config {
        final double min, max, radiansPerTick, maxRate, deceleration, trackingGain, tolerance;
        private double seamStay = 0, seamLeave = 0;
        private long seamWait = 0;
        private boolean monitorStall = true;

        /** Limits are usable software limits, inside any mechanical and wiring limits. */
        public Config(double min, double max, double motorTicksPerTurn, double motorTurnsPerTurretTurn,
                      int encoderSign, double maxRate, double deceleration, double trackingGain,
                      double tolerance) {
            if (!Double.isFinite(min) || !Double.isFinite(max) || !(min < 0 && max > 0)
                    || max - min >= 2 * TURN || !positive(motorTicksPerTurn)
                    || !positive(motorTurnsPerTurretTurn) || Math.abs(encoderSign) != 1
                    || !positive(maxRate) || !positive(deceleration) || !positive(trackingGain)
                    || !positive(tolerance) || tolerance >= Math.PI / 2) {
                throw new IllegalArgumentException("Invalid turret calibration or software limits");
            }
            double scale = TURN / (motorTicksPerTurn * motorTurnsPerTurretTurn);
            if (!positive(scale)) throw new IllegalArgumentException("Invalid encoder conversion");
            this.min = min;
            this.max = max;
            this.radiansPerTick = encoderSign * scale;
            this.maxRate = maxRate;
            this.deceleration = deceleration;
            this.trackingGain = trackingGain;
            this.tolerance = tolerance;
        }

        /**
         * 1周ちょうど回れるタレットの、後ろの境目での行ったり来たりを防ぐ。
         * 目標が端を越えても、stay までなら端で待つ。leave までなら wait の間だけ端で待つ。
         * それより越えたら、すぐ反対回りで回り直す。
         */
        public Config waitingAtSeam(double stayRadians, double leaveRadians, long waitNanos) {
            if (!(stayRadians >= 0 && leaveRadians >= stayRadians && leaveRadians < Math.PI / 2) || waitNanos < 0) {
                throw new IllegalArgumentException("Invalid seam limits");
            }
            seamStay = stayRadians;
            seamLeave = leaveRadians;
            seamWait = waitNanos;
            return this;
        }

        /** 出力を切った練習中は、指令に対して動かないことを固着と判定しない。 */
        public Config monitoringStall(boolean enabled) {
            monitorStall = enabled;
            return this;
        }

        private static boolean positive(double number) {
            return Double.isFinite(number) && number > 0;
        }
    }

    public static final class EncoderSample {
        public final long captureNanos;
        public final double ticks;
        private final Object epoch;

        /** Epoch must change if the source, zero or counter continuity changes. */
        public EncoderSample(long captureNanos, double ticks, Object epoch) {
            this.captureNanos = captureNanos;
            this.ticks = ticks;
            this.epoch = Objects.requireNonNull(epoch);
        }
    }

    /** One verified origin, signed conversion and extent, shared across commands and modes. */
    public static final class Reference {
        private final Config config;
        private EncoderSample origin;
        private final double verifiedMin, verifiedMax, recoveryRate;
        private final long maxSampleAge, stallTime, outputTimeout;
        private Status fault;
        private EncoderSample lastSample;
        private double stalledTicks;
        private long stalledAt;

        private Reference(Config config, EncoderSample origin, double verifiedMin, double verifiedMax,
                          double recoveryRate, long maxSampleAge, long stallTime, long outputTimeout) {
            this.config = config;
            this.origin = origin;
            this.verifiedMin = verifiedMin;
            this.verifiedMax = verifiedMax;
            this.recoveryRate = recoveryRate;
            this.maxSampleAge = maxSampleAge;
            this.stallTime = stallTime;
            this.outputTimeout = outputTimeout;
        }

        /**
         * Caller must confirm the hand-aligned origin, signed encoder scale, physical travel,
         * braking limit and an independent output timeout before enabling a real adapter.
         * Unknown measurements or a conversion mismatch leave the subsystem disabled.
         */
        public static Reference verified(Config config, EncoderSample origin, double measuredSignedTicksPerRadian,
                                         double verifiedMin, double verifiedMax, double recoveryRate,
                                         long maxSampleAge, long stallTime, long outputTimeout) {
            if (config == null || origin == null || !Double.isFinite(origin.ticks)
                    || !Double.isFinite(measuredSignedTicksPerRadian)
                    || Math.abs(measuredSignedTicksPerRadian*config.radiansPerTick - 1) > SCALE_TOLERANCE
                    || !Double.isFinite(verifiedMin) || !Double.isFinite(verifiedMax)
                    || !(verifiedMin < config.min && verifiedMax > config.max)
                    || !Config.positive(recoveryRate) || recoveryRate > config.maxRate
                    || maxSampleAge <= 0 || stallTime <= maxSampleAge || outputTimeout <= 0) return null;
            return new Reference(config,origin,verifiedMin,verifiedMax,recoveryRate,maxSampleAge,stallTime,outputTimeout);
        }
    }

    public static final class Tracking {
        public final Status status;
        public final double angleRadians, targetRadians, errorRadians;

        private Tracking(Status status, double angle, double target) {
            this.status = status;
            angleRadians = angle;
            targetRadians = target;
            errorRadians = target - angle;
        }

        public boolean hasTarget() {
            return status == Status.TRACKING || status == Status.UNWINDING || status == Status.ALIGNED;
        }
    }

    private Config config;
    private Reference reference;
    private final DoubleConsumer rateOutput;
    private double unwindTarget = Double.NaN;
    private long pastSeamSince = Long.MIN_VALUE;
    private double commandedRate, progressTicks;
    private long lastProgressNanos;

    /** Pass the original hand-aligned reference through mode changes. Null disables output. */
    public TurretSubsystem(Reference reference, DoubleConsumer rateOutput) {
        this.rateOutput = Objects.requireNonNull(rateOutput);
        this.reference = reference;
        this.config = reference == null ? null : reference.config;
    }

    /** Replaces the origin after the operator confirmed the present direction. Null disables output. */
    public void useReference(Reference confirmed) {
        stop();
        reference = confirmed;
        config = confirmed == null ? null : confirmed.config;
    }

    /** 今の角度。正面が決まっていないか、値が読めない時は NaN。 */
    public double angleRadians(EncoderSample sample) {
        if (reference == null || sample == null || sample.epoch != reference.origin.epoch
                || sample.captureNanos < reference.origin.captureNanos || reference.fault == Status.REFERENCE_LOST) {
            return Double.NaN;
        }
        double angle = angle(sample);
        return angle >= reference.verifiedMin && angle <= reference.verifiedMax ? angle : Double.NaN;
    }

    /** Encoder count at angle zero, for display. */
    public double originTicks() {
        return reference == null ? Double.NaN : reference.origin.ticks;
    }

    /** Requested bearing may wrap. Measured and selected positions stay unwrapped. */
    public Tracking track(long now, EncoderSample sample, double bearingRadians) {
        return track(now, sample, bearingRadians, 0);
    }

    /** targetRate is how fast the bearing itself moves, for example the opposite of the chassis turn rate. */
    public Tracking track(long now, EncoderSample sample, double bearingRadians, double targetRate) {
        if (!Double.isFinite(targetRate)) targetRate = 0;
        Tracking fault = checkEncoder(now,sample);
        if (fault != null) return fault;
        double angle = angle(sample);
        // 境目の端で待っている間の、わずかな行き過ぎでは止めない。
        double overshoot = Math.max(ANGLE_EPSILON, config.seamStay);
        if (angle < config.min - overshoot || angle > config.max + overshoot) {
            return returnInward(now, sample, angle);
        }
        if (!Double.isFinite(bearingRadians)) return idle(Status.NO_TARGET, angle);

        boolean unwinding = Double.isFinite(unwindTarget);
        double target = nearestInRange(bearingRadians, unwinding ? unwindTarget : angle);
        boolean reachable = Double.isFinite(target);
        if (reachable && config.seamLeave > 0) {
            double atSeam = waitAtSeam(now, sample, angle, bearingRadians, unwinding);
            if (Double.isFinite(atSeam)) {
                double end = atSeam > 0 ? config.max : config.min;
                if (unwinding && Math.abs(end - angle) <= config.seamLeave) unwindTarget = Double.NaN;
                else if (unwinding) unwindTarget = end;
                return new Tracking(Double.isFinite(unwindTarget) ? Status.UNWINDING
                        : Math.abs(atSeam - angle) <= config.tolerance ? Status.ALIGNED : Status.TRACKING, angle, atSeam);
            }
        }
        // Hold at the nearest end instead of stopping. The driver sees OUT_OF_REACH.
        if (!reachable) target = nearestEnd(bearingRadians);
        double error = target - angle;
        if (Math.abs(error) <= config.tolerance) {
            if (reachable && targetRate != 0) {
                unwindTarget = Double.NaN;
                command(sample, limited(now, sample, angle, targetRate));
            } else {
                stop();
            }
            return new Tracking(reachable ? Status.ALIGNED : Status.OUT_OF_REACH, angle, target);
        }

        // 回り直しは、目標の近くまで来たら終わり。残りは普通の追尾で合わせる。
        if (unwinding && config.seamLeave > 0 && Math.abs(error) <= config.seamLeave) unwinding = false;
        // A bounded move longer than half a turn must take the opposite route.
        unwinding |= Math.abs(error) > Math.PI + ANGLE_EPSILON;
        unwindTarget = unwinding ? target : Double.NaN;
        command(sample, limited(now, sample, angle, error*config.trackingGain + (reachable && !unwinding ? targetRate : 0)));
        return new Tracking(!reachable ? Status.OUT_OF_REACH : unwinding ? Status.UNWINDING : Status.TRACKING, angle, target);
    }

    /**
     * 目標が端を少しだけ越えた時、端へ向ける。戻り値は、端の先まで数えた本当の目標。待たない時は NaN。
     * 回り直している間は、行き先の端で同じように考えるので、途中で引き返さない。
     */
    private double waitAtSeam(long now, EncoderSample sample, double angle, double bearing, boolean unwinding) {
        double from = unwinding ? unwindTarget : angle;
        double wanted = bearing + TURN * Math.rint((from - bearing) / TURN);
        double past = Math.max(wanted - config.max, config.min - wanted);
        double end = wanted > 0 ? config.max : config.min;
        boolean nearEnd = Math.abs(end - angle) <= config.seamLeave;
        if (past <= config.seamStay || !nearEnd || unwinding) pastSeamSince = Long.MIN_VALUE;
        else if (pastSeamSince == Long.MIN_VALUE) pastSeamSince = now;
        if (past <= 0 || past > config.seamLeave) return Double.NaN;
        boolean wait = past <= config.seamStay || unwinding || (nearEnd && now - pastSeamSince < config.seamWait);
        if (!wait) return Double.NaN;
        command(sample, limited(now, sample, angle, (end - angle) * config.trackingGain));
        return wanted;
    }

    /** Keeps a requested rate within the speed limit and able to stop before the software limit ahead. */
    private double limited(long now, EncoderSample sample, double angle, double rate) {
        double room = Math.max(0, rate > 0 ? config.max - angle : angle - config.min);
        return Math.copySign(Math.min(Math.abs(rate), Math.min(config.maxRate, brakingRate(now,sample,room))), rate);
    }

    /** Explicit return request. Only trusted samples in the verified corridor may move inward. */
    public Tracking recoverInward(long now, EncoderSample sample) {
        Tracking fault = checkEncoder(now,sample);
        if (fault != null) return fault;
        double angle = angle(sample);
        if (angle >= config.min && angle <= config.max) return idle(Status.NO_TARGET,angle);
        return returnInward(now, sample, angle);
    }

    private Tracking returnInward(long now, EncoderSample sample, double angle) {
        double target = angle < config.min ? config.min + config.tolerance : config.max - config.tolerance;
        double error = target - angle;
        command(sample,Math.copySign(Math.min(reference.recoveryRate,brakingRate(now,sample,Math.abs(error))),error));
        return new Tracking(Status.RECOVERING,angle,target);
    }

    /** Low-speed operator movement. Works through a stall; stops only at a trusted soft limit. */
    public void manual(EncoderSample sample, double requestedRate) {
        if (reference == null || !Double.isFinite(requestedRate)) { stop(); return; }
        double rate = Math.max(-reference.recoveryRate, Math.min(reference.recoveryRate, requestedRate));
        boolean trusted = sample != null && Double.isFinite(sample.ticks) && sample.epoch == reference.origin.epoch
                && reference.fault != Status.REFERENCE_LOST;
        if (trusted && (rate > 0 ? angle(sample) >= config.max : angle(sample) <= config.min)) rate = 0;
        unwindTarget = Double.NaN;
        commandedRate = 0;
        rateOutput.accept(rate);
    }

    /** Operator confirmed the present physical angle. This is the only way out of a lost origin. */
    public boolean rezero(EncoderSample sample, double knownAngleRadians) {
        stop();
        if (reference == null || sample == null || !Double.isFinite(sample.ticks)
                || !(knownAngleRadians >= reference.verifiedMin && knownAngleRadians <= reference.verifiedMax)) return false;
        reference.origin = new EncoderSample(sample.captureNanos,
                sample.ticks - knownAngleRadians / config.radiansPerTick, sample.epoch);
        reference.fault = null;
        reference.lastSample = null;
        return true;
    }

    private double angle(EncoderSample sample) {
        return (sample.ticks-reference.origin.ticks)*config.radiansPerTick;
    }

    private double brakingRate(long now, EncoderSample sample, double room) {
        // Reserve travel for old samples, the next sample interval and an independent output timeout.
        double time = ((double)(now-sample.captureNanos)+reference.maxSampleAge+reference.outputTimeout)/1e9;
        double guard = config.deceleration*time;
        return 2*config.deceleration*room/(Math.sqrt(guard*guard+2*config.deceleration*room)+guard);
    }

    private Tracking checkEncoder(long now, EncoderSample sample) {
        if (reference == null) return idle(Status.DISABLED,Double.NaN);
        if (reference.fault != null && reference.fault != Status.ENCODER_STALL) return idle(reference.fault,Double.NaN);
        // One bad or old value only skips this cycle. The next good value continues.
        if (sample == null || !Double.isFinite(sample.ticks)) return idle(Status.INVALID_ENCODER,Double.NaN);
        if (sample.epoch != reference.origin.epoch || sample.captureNanos < reference.origin.captureNanos) {
            return latch(Status.REFERENCE_LOST);
        }
        long age = now-sample.captureNanos;
        EncoderSample last = reference.lastSample;
        if (age < 0 || age > reference.maxSampleAge || (last != null && (sample.captureNanos < last.captureNanos
                || (sample.captureNanos == last.captureNanos && sample.ticks != last.ticks)))) {
            return idle(Status.ENCODER_STALE,Double.NaN);
        }
        if (reference.fault == Status.ENCODER_STALL) {
            if (Math.abs(sample.ticks-reference.stalledTicks)*Math.abs(config.radiansPerTick) < STALL_RELEASE
                    && now-reference.stalledAt < STALL_RETRY) {
                return idle(Status.ENCODER_STALL,Double.NaN);
            }
            reference.fault = null;
        }
        double angle = angle(sample);
        if (!Double.isFinite(angle) || angle < reference.verifiedMin || angle > reference.verifiedMax) {
            // Not latched: it works again once the turret is turned back by hand or by the operator.
            return idle(Status.OUTSIDE_VERIFIED_TRAVEL,Double.NaN);
        }
        reference.lastSample = sample;
        if (!config.monitorStall || Math.abs(commandedRate) < STALL_MINIMUM_RATE) {
            progressTicks = sample.ticks;
            lastProgressNanos = sample.captureNanos;
        } else {
            double progress = (sample.ticks-progressTicks)*Math.signum(commandedRate*config.radiansPerTick);
            if (progress >= 1 - ANGLE_EPSILON) {
                progressTicks = sample.ticks;
                lastProgressNanos = sample.captureNanos;
            } else if (now-lastProgressNanos >= reference.stallTime) {
                reference.stalledTicks = sample.ticks;
                reference.stalledAt = now;
                return latch(Status.ENCODER_STALL);
            }
        }
        return null;
    }

    private void command(EncoderSample sample, double rate) {
        if (Math.signum(rate) != Math.signum(commandedRate)) {
            progressTicks = sample.ticks;
            lastProgressNanos = sample.captureNanos;
        }
        commandedRate = rate;
        rateOutput.accept(rate);
    }

    private Tracking latch(Status fault) {
        reference.fault = fault;
        return idle(fault,Double.NaN);
    }

    private double nearestInRange(double bearing, double reference) {
        double wrapped = bearing % TURN;
        double first = Math.ceil((config.min - wrapped - ANGLE_EPSILON) / TURN);
        double last = Math.floor((config.max - wrapped + ANGLE_EPSILON) / TURN);
        if (first > last) return Double.NaN;
        double nearest = Math.rint((reference - wrapped) / TURN);
        double turn = Math.max(first, Math.min(last, nearest));
        return Math.max(config.min, Math.min(config.max, wrapped + turn * TURN));
    }

    private double nearestEnd(double bearing) {
        double toMin = Math.abs(Math.IEEEremainder(bearing - config.min, TURN));
        double toMax = Math.abs(Math.IEEEremainder(bearing - config.max, TURN));
        return toMin < toMax ? config.min : config.max;
    }

    private Tracking idle(Status status, double angle) {
        stop();
        return new Tracking(status, angle, Double.NaN);
    }

    public void stop() {
        unwindTarget = Double.NaN;
        pastSeamSince = Long.MIN_VALUE;
        commandedRate = 0;
        rateOutput.accept(0);
    }
}
