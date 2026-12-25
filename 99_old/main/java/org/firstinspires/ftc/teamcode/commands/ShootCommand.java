package org.firstinspires.ftc.teamcode.commands;

import java.util.concurrent.TimeUnit;
import java.util.function.BooleanSupplier;
import java.util.function.LongSupplier;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.constants.MechanismSettings;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetReadiness;

/** LB。給弾開始を判定し、LBを離したらインテイク、シューターの順に止める。 */
public class ShootCommand extends CommandBase {
    private static final long MINIMUM_HOLD_NANOS = TimeUnit.MILLISECONDS.toNanos(500);
    // 仮の停止間隔。実機で調整する。
    private static final long SHOOTER_STOP_DELAY_NANOS = TimeUnit.MILLISECONDS.toNanos(500);

    private enum Phase {
        WAITING_TO_FEED,
        FEEDING,
        WAITING_TO_STOP
    }

    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final double shooterTargetRpm;
    private final double intakeFeedRpm;
    private final double sustainedDropRpm;
    private final long sustainedDropNanos;
    private final TargetReadiness hood;
    private final TargetReadiness turret;
    private final BooleanSupplier shootRequested;
    private final LongSupplier nanoTime;

    private Phase phase;
    private long pressedAtNanos;
    private long releasedAtNanos;
    private Long lowSpeedSinceNanos;

    public ShootCommand(IntakeSubsystem intake, ShooterSubsystem shooter,
                        MechanismSettings settings, TargetReadiness hood, TargetReadiness turret,
                        BooleanSupplier shootRequested, LongSupplier nanoTime) {
        this.intake = intake;
        this.shooter = shooter;
        this.shooterTargetRpm = settings.shooterTargetRpm;
        this.intakeFeedRpm = settings.intakeFeedRpm;
        this.sustainedDropRpm = settings.sustainedShooterDropRpm;
        this.sustainedDropNanos = TimeUnit.MILLISECONDS.toNanos(settings.sustainedShooterDropMillis);
        this.hood = hood;
        this.turret = turret;
        this.shootRequested = shootRequested;
        this.nanoTime = nanoTime;
        addRequirements(intake, shooter);
    }

    @Override
    public void initialize() {
        startWaitingToFeed(nanoTime.getAsLong());
    }

    @Override
    public void execute() {
        long nowNanos = nanoTime.getAsLong();
        if (!shootRequested.getAsBoolean()) {
            if (phase != Phase.WAITING_TO_STOP) {
                releasedAtNanos = nowNanos;
                phase = Phase.WAITING_TO_STOP;
            }
            intake.stop();
            return;
        }

        if (phase == Phase.WAITING_TO_STOP) {
            startWaitingToFeed(nowNanos);
        }
        shooter.runAtRpm(shooterTargetRpm);

        if (phase == Phase.WAITING_TO_FEED
                && nowNanos - pressedAtNanos >= MINIMUM_HOLD_NANOS
                && shooter.isAtTargetSpeed() && hood.isAtTarget() && turret.isAtTarget()) {
            phase = Phase.FEEDING;
        }
        if (phase == Phase.FEEDING && isSpeedDropSustained(nowNanos)) {
            phase = Phase.WAITING_TO_FEED;
            lowSpeedSinceNanos = null;
        }

        if (phase == Phase.FEEDING) {
            intake.runAtRpm(intakeFeedRpm);
        } else {
            intake.stop();
        }
    }

    @Override
    public boolean isFinished() {
        return phase == Phase.WAITING_TO_STOP
                && nanoTime.getAsLong() - releasedAtNanos >= SHOOTER_STOP_DELAY_NANOS;
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        shooter.stop();
    }

    private void startWaitingToFeed(long nowNanos) {
        phase = Phase.WAITING_TO_FEED;
        pressedAtNanos = nowNanos;
        lowSpeedSinceNanos = null;
    }

    private boolean isSpeedDropSustained(long nowNanos) {
        // 目標が負のRPMでも、目標方向の速度が下がったかで判定する。
        double measuredRpmInTargetDirection = shooter.getMeasuredRpm() * Math.signum(shooterTargetRpm);
        double minimumRpm = Math.abs(shooterTargetRpm) - sustainedDropRpm;
        if (Double.isFinite(measuredRpmInTargetDirection) && measuredRpmInTargetDirection > minimumRpm) {
            lowSpeedSinceNanos = null;
            return false;
        }
        if (lowSpeedSinceNanos == null) {
            lowSpeedSinceNanos = nowNanos;
        }
        return nowNanos - lowSpeedSinceNanos >= sustainedDropNanos;
    }
}
