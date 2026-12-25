package org.firstinspires.ftc.teamcode.biobuzz27.auto;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.LongFunction;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.CoordinateTransform;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;

/** Follows supplied field waypoints, stops to shoot one confirmed ball and waits for shutdown. */
public final class AutoCommand extends CommandBase {
    public enum State { DRIVING, SHOOTING, STOP_DELAY, DONE, BLOCKED, NO_FRESH_POSE,
        NO_AIM, TIMEOUT, CANCELLED, CONTROL_ERROR }

    public static final class Config {
        final double maxSpeed, maxTurnRate, positionTolerance, headingTolerance;
        final double positionGain, headingGain;
        final long maxPoseAgeNanos, timeoutNanos;

        public Config(double maxSpeed, double maxTurnRate, double positionTolerance,
                      double headingTolerance, double positionGain, double headingGain,
                      long maxPoseAgeNanos, long timeoutNanos) {
            if (!positive(maxSpeed) || !positive(maxTurnRate) || !positive(positionTolerance)
                    || !positive(headingTolerance) || headingTolerance >= Math.PI
                    || !positive(positionGain) || !positive(headingGain)
                    || maxPoseAgeNanos <= 0 || timeoutNanos <= 0) {
                throw new IllegalArgumentException("Invalid auto gains, limits or timing");
            }
            this.maxSpeed = maxSpeed;
            this.maxTurnRate = maxTurnRate;
            this.positionTolerance = positionTolerance;
            this.headingTolerance = headingTolerance;
            this.positionGain = positionGain;
            this.headingGain = headingGain;
            this.maxPoseAgeNanos = maxPoseAgeNanos;
            this.timeoutNanos = timeoutNanos;
        }

        private static boolean positive(double value) {
            return Double.isFinite(value) && value > 0;
        }
    }

    private final Config config;
    private final DriveSubsystem drive;
    private final LauncherSubsystem launcher;
    private final LongSupplier clock;
    private final Supplier<Pose2d> estimate;
    private final Supplier<Long> lastPose;
    private final LongFunction<AimSolver.Solution> aim;
    private final Supplier<LauncherSubsystem.Feedback> feedback;
    private final BooleanSupplier shotReleased;
    private final Pose2d[] waypoints;
    private State state = State.CANCELLED;
    private String driveStatus = "IDLE";
    private int waypointIndex;
    private long started;
    private boolean feedStarted;

    /** Release sensing must be cleared before each run, then latch on one confirmed ball exit. */
    public AutoCommand(Config config, DriveSubsystem drive, LauncherSubsystem launcher,
                       LongSupplier clock, Supplier<Pose2d> estimate, Supplier<Long> lastPose,
                       LongFunction<AimSolver.Solution> aim, Supplier<LauncherSubsystem.Feedback> feedback,
                       BooleanSupplier shotReleased, Pose2d... waypoints) {
        this.config = Objects.requireNonNull(config);
        this.drive = Objects.requireNonNull(drive);
        this.launcher = Objects.requireNonNull(launcher);
        this.clock = Objects.requireNonNull(clock);
        this.estimate = Objects.requireNonNull(estimate);
        this.lastPose = Objects.requireNonNull(lastPose);
        this.aim = Objects.requireNonNull(aim);
        this.feedback = Objects.requireNonNull(feedback);
        this.shotReleased = Objects.requireNonNull(shotReleased);
        if (waypoints.length == 0) throw new IllegalArgumentException("Auto needs a shooting pose");
        this.waypoints = waypoints.clone();
        for (Pose2d waypoint : this.waypoints) Objects.requireNonNull(waypoint);
        addRequirements(drive, launcher, launcher.turret());
    }

    @Override public void initialize() {
        zeroOutputs();
        started = clock.getAsLong();
        waypointIndex = 0;
        feedStarted = false;
        driveStatus = "IDLE";
        state = shotReleased.getAsBoolean() ? State.CONTROL_ERROR : State.DRIVING;
    }

    @Override public void execute() {
        if (isFinished()) return;
        try {
            step(clock.getAsLong());
        } catch (RuntimeException failure) {
            try { finish(State.CONTROL_ERROR); }
            catch (RuntimeException stopping) { if (stopping != failure) failure.addSuppressed(stopping); }
            throw failure;
        }
    }

    private void step(long now) {
        if (now - started < 0 || now - started >= config.timeoutNanos) {
            finish(State.TIMEOUT);
            return;
        }
        boolean released = shotReleased.getAsBoolean();
        if (released && !feedStarted) {
            finish(State.CONTROL_ERROR);
            return;
        }
        if (state == State.STOP_DELAY || released) {
            state = State.STOP_DELAY;
            launcher.update(now, false, null, null);
            if (launcher.phase() == LauncherSubsystem.Phase.IDLE) finish(State.DONE);
            return;
        }
        Long time = lastPose.get();
        Pose2d pose = estimate.get();
        if (pose == null || time == null || now - time < 0 || now - time > config.maxPoseAgeNanos) {
            finish(State.NO_FRESH_POSE);
            return;
        }
        if (state == State.DRIVING) {
            driveToWaypoint(pose);
        }
        if (state == State.SHOOTING) {
            AimSolver.Solution solution = aim.apply(now);
            if (solution == null || solution.status != AimSolver.Status.READY) {
                finish(State.NO_AIM);
            } else {
                launcher.update(now, true, solution, feedback.get());
                feedStarted |= launcher.phase() == LauncherSubsystem.Phase.FEEDING;
            }
        }
    }

    private void driveToWaypoint(Pose2d pose) {
        Pose2d target = waypoints[waypointIndex];
        double dx = target.position.xMeters - pose.position.xMeters;
        double dy = target.position.yMeters - pose.position.yMeters;
        double distance = Math.hypot(dx, dy);
        double turn = CoordinateTransform.fieldToRobot(pose, target).headingRadians;
        boolean atPosition = distance <= config.positionTolerance;
        boolean atHeading = Math.abs(turn) <= config.headingTolerance;
        if (atPosition && atHeading) {
            drive.stop();
            driveStatus = "IDLE";
            waypointIndex++;
            if (waypointIndex == waypoints.length) state = State.SHOOTING;
            return;
        }

        double gain = atPosition ? 0 : Math.min(config.positionGain, config.maxSpeed / distance);
        double rotation = atHeading ? 0 : Math.copySign(
                Math.min(config.maxTurnRate, Math.abs(turn) * config.headingGain), turn);
        driveStatus = drive.driveField(dx * gain, dy * gain, rotation);
        if (!"DRIVING".equals(driveStatus)) {
            finish("NO_FRESH_POSE".equals(driveStatus) ? State.NO_FRESH_POSE : State.BLOCKED);
        }
    }

    private void finish(State result) {
        state = result;
        zeroOutputs();
    }

    private void zeroOutputs() {
        RuntimeException driveError = null;
        try {
            drive.stop();
        } catch (RuntimeException error) {
            driveError = error;
        }
        try {
            launcher.stop();
        } catch (RuntimeException error) {
            if (driveError == null) throw error;
            if (driveError != error) driveError.addSuppressed(error);
        }
        if (driveError != null) throw driveError;
    }

    @Override public boolean isFinished() {
        return state != State.DRIVING && state != State.SHOOTING && state != State.STOP_DELAY;
    }

    @Override public void end(boolean interrupted) {
        if (interrupted && !isFinished()) state = State.CANCELLED;
        zeroOutputs();
    }

    public State state() {
        return state;
    }

    public String driveStatus() {
        return driveStatus;
    }
}
