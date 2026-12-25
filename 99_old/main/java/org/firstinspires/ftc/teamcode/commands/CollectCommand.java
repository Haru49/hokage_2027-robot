package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** RB。インテイクで回収し、シューターは停止する。終了・中断時は両方停止。 */
public class CollectCommand extends CommandBase {
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final double intakeCollectRpm;

    public CollectCommand(IntakeSubsystem intake, ShooterSubsystem shooter, double intakeCollectRpm) {
        this.intake = intake;
        this.shooter = shooter;
        this.intakeCollectRpm = intakeCollectRpm;
        addRequirements(intake, shooter);
    }

    @Override
    public void execute() {
        intake.runAtRpm(intakeCollectRpm);
        shooter.stop();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        shooter.stop();
    }
}
