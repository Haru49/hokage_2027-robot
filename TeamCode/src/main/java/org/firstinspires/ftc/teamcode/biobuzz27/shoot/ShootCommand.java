package org.firstinspires.ftc.teamcode.biobuzz27.shoot;

import java.util.Objects;
import java.util.function.BooleanSupplier;
import java.util.function.LongFunction;
import java.util.function.LongSupplier;
import java.util.function.Supplier;

import com.seattlesolvers.solverslib.command.CommandBase;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimSolver;

/** TeleOp binding for a held trigger. Keeps ownership during the release delay. */
public final class ShootCommand extends CommandBase {
    private final LauncherSubsystem launcher;
    private final LongSupplier clock;
    private final BooleanSupplier held, override;
    private final LongFunction<AimSolver.Solution> aim;
    private final Supplier<LauncherSubsystem.Feedback> feedback;
    private boolean alwaysAim;
    private BooleanSupplier wait = () -> false;

    public ShootCommand(LauncherSubsystem launcher, LongSupplier clock,
                        BooleanSupplier held, LongFunction<AimSolver.Solution> aim,
                        Supplier<LauncherSubsystem.Feedback> feedback) {
        this(launcher, clock, held, () -> false, aim, feedback);
    }

    /** Override also starts a shot by itself, without waiting for the readiness checks. */
    public ShootCommand(LauncherSubsystem launcher, LongSupplier clock,
                        BooleanSupplier held, BooleanSupplier override, LongFunction<AimSolver.Solution> aim,
                        Supplier<LauncherSubsystem.Feedback> feedback) {
        this.override = Objects.requireNonNull(override);
        this.launcher = Objects.requireNonNull(launcher);
        this.clock = Objects.requireNonNull(clock);
        this.held = Objects.requireNonNull(held);
        this.aim = Objects.requireNonNull(aim);
        this.feedback = Objects.requireNonNull(feedback);
        addRequirements(launcher, launcher.turret());
    }

    /** ボタンを押していない間も、タレットを狙いに向け続ける。ボタンは撃つことだけを決める。 */
    public ShootCommand alwaysAiming() {
        alwaysAim = true;
        return this;
    }

    /** この間は、シューターを回して狙いを合わせるだけで、球は送らない。強制発射は待たない。 */
    public ShootCommand waitingWhile(BooleanSupplier wait) {
        this.wait = Objects.requireNonNull(wait);
        return this;
    }

    @Override public void initialize() {
        launcher.stop();
    }

    @Override public void execute() {
        try {
            boolean forced = override.getAsBoolean();
            boolean wanted = held.getAsBoolean() || forced;
            // Read first and take the time after it. The other way round the sample looks like it is from the future.
            LauncherSubsystem.Feedback sample = wanted || alwaysAim ? feedback.get() : null;
            long now = clock.getAsLong();
            if (wanted && !forced && wait.getAsBoolean()) {
                launcher.prepare(now, aim.apply(now), sample);
            } else if (wanted) {
                launcher.update(now, true, forced, aim.apply(now), sample);
            } else if (alwaysAim) {
                launcher.follow(now, aim.apply(now), sample);
            } else {
                launcher.update(now, false, null, null);
            }
        } catch (RuntimeException failure) {
            try { launcher.stop(); }
            catch (RuntimeException stopping) { if (stopping != failure) failure.addSuppressed(stopping); }
            throw failure;
        }
    }

    @Override public void end(boolean interrupted) {
        launcher.stop();
    }
}
