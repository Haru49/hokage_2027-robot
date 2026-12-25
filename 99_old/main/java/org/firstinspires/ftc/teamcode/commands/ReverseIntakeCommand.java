package org.firstinspires.ftc.teamcode.commands;

import com.seattlesolvers.solverslib.command.CommandBase;

import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/** RT。インテイクを逆転し、シューターは停止する。終了・中断時は両方停止。 */
public class ReverseIntakeCommand extends CommandBase {
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final double intakeReverseRpm;

    public ReverseIntakeCommand(IntakeSubsystem intake, ShooterSubsystem shooter,
                                double intakeReverseRpm) {
        this.intake = intake;
        this.shooter = shooter;
        this.intakeReverseRpm = intakeReverseRpm;
        addRequirements(intake, shooter);
    }

    @Override
    public void execute() {
        intake.runAtRpm(intakeReverseRpm);
        shooter.stop();
    }

    @Override
    public void end(boolean interrupted) {
        intake.stop();
        shooter.stop();
    }
}
