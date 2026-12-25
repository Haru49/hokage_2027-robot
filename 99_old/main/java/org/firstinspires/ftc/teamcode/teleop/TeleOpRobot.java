package org.firstinspires.ftc.teamcode.teleop;

import java.util.function.LongSupplier;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import com.seattlesolvers.solverslib.command.RunCommand;
import com.seattlesolvers.solverslib.command.button.Trigger;

import org.firstinspires.ftc.teamcode.commands.CollectCommand;
import org.firstinspires.ftc.teamcode.commands.ReverseIntakeCommand;
import org.firstinspires.ftc.teamcode.commands.ShootCommand;
import org.firstinspires.ftc.teamcode.hardware.DriveMotors;
import org.firstinspires.ftc.teamcode.constants.MechanismSettings;
import org.firstinspires.ftc.teamcode.hardware.RpmMotor;
import org.firstinspires.ftc.teamcode.subsystems.DriveSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.TargetReadiness;

/**
 * TeleOp中のロボット全体。サブシステムを作り、gamepad1の操作をCommandに割り当て、停止をまとめる。
 *
 * <p>ハードウェアに直接触れないので、模擬モーターと {@link Gamepad} を渡せばPCでテストできる。
 * OpModeは {@link CommandBasedTeleOp}。
 *
 * <ul>
 *   <li>足回り: 左スティックで前後・横、右スティックXで旋回（既定Command）。</li>
 *   <li>機構: RT（逆転） ＞ LB（射出）とその停止処理 ＞ RB（回収）。</li>
 * </ul>
 */
public class TeleOpRobot {
    private final Gamepad driverGamepad;
    private final MechanismSettings settings;
    private final boolean isMechanismEnabled;

    private final DriveSubsystem drive;
    private final IntakeSubsystem intake;
    private final ShooterSubsystem shooter;
    private final ShootCommand shootCommand;

    public TeleOpRobot(Gamepad driverGamepad, DriveMotors driveMotors,
                       RpmMotor intakeMotor, RpmMotor shooterMotor, MechanismSettings settings) {
        this(driverGamepad, driveMotors, intakeMotor, shooterMotor, settings,
                TargetReadiness.UNAVAILABLE, TargetReadiness.UNAVAILABLE, System::nanoTime);
    }

    public TeleOpRobot(Gamepad driverGamepad, DriveMotors driveMotors,
                       RpmMotor intakeMotor, RpmMotor shooterMotor, MechanismSettings settings,
                       TargetReadiness hood, TargetReadiness turret, LongSupplier nanoTime) {
        this.driverGamepad = driverGamepad;
        this.settings = settings;
        this.isMechanismEnabled = settings.areAllValuesSet();

        drive = new DriveSubsystem(driveMotors);
        intake = new IntakeSubsystem(intakeMotor);
        shooter = new ShooterSubsystem(shooterMotor, settings.shooterToleranceRpm);
        shootCommand = settings.isShootingConfigured()
                ? new ShootCommand(intake, shooter, settings, hood, turret,
                        () -> getRequestedMechanismMode() == MechanismMode.SHOOT, nanoTime)
                : null;

        drive.setDefaultCommand(new RunCommand(this::driveWithGamepad, drive));
        intake.setDefaultCommand(new RunCommand(intake::stop, intake));
        shooter.setDefaultCommand(new RunCommand(shooter::stop, shooter));

        // 実機の値が未設定なら機構のボタンを割り当てない（既定Commandで停止し続ける）
        if (isMechanismEnabled) {
            bindMechanismButtons();
        }

        // INIT直後は全6モーターを出力ゼロにする
        stopAll();
    }

    /** 現在の入力と射出の停止処理から機構モードを選ぶ。 */
    public MechanismMode getMechanismMode() {
        if (!isMechanismEnabled) {
            return MechanismMode.STOPPED;
        }
        MechanismMode requestedMode = getRequestedMechanismMode();
        if (requestedMode == MechanismMode.SHOOT) {
            return shootCommand != null ? MechanismMode.SHOOT : MechanismMode.STOPPED;
        }
        if (requestedMode != MechanismMode.REVERSE && shootCommand != null
                && CommandScheduler.getInstance().isScheduled(shootCommand)) {
            return MechanismMode.SHOOT_STOPPING;
        }
        return requestedMode;
    }

    private MechanismMode getRequestedMechanismMode() {
        return MechanismMode.select(driverGamepad.right_trigger, driverGamepad.left_bumper,
                driverGamepad.right_bumper, settings.reverseTriggerThreshold);
    }

    public boolean isMechanismEnabled() {
        return isMechanismEnabled;
    }

    /** シューターが目標RPMで回り、実測RPMが許容差以内なら true。 */
    public boolean isShooterReady() {
        return shooter.isAtTargetSpeed();
    }

    /**
     * 実行中のCommandをすべて中断し、全6モーターに出力ゼロを指令する。
     * 中断したCommandの {@code end()} の後に停止するので、どのCommandの出力も残らない。
     */
    public void stopAll() {
        CommandScheduler.getInstance().cancelAll();
        drive.stop();
        intake.stop();
        shooter.stop();
    }

    public DriveSubsystem getDrive() {
        return drive;
    }

    public IntakeSubsystem getIntake() {
        return intake;
    }

    public ShooterSubsystem getShooter() {
        return shooter;
    }

    /** 前進が正。スティックを前に倒すとSDKの {@code left_stick_y} は負になるので反転する。 */
    public double getForwardInput() {
        return -driverGamepad.left_stick_y;
    }

    /** 右移動が正。 */
    public double getStrafeInput() {
        return driverGamepad.left_stick_x;
    }

    /** 右旋回が正。 */
    public double getTurnInput() {
        return driverGamepad.right_stick_x;
    }

    private void driveWithGamepad() {
        drive.drive(getForwardInput(), getStrafeInput(), getTurnInput());
    }

    private void bindMechanismButtons() {
        // RTはShootCommandを即中断し、停止処理中でも逆転に切り替える。
        new Trigger(() -> getMechanismMode() == MechanismMode.REVERSE)
                .whileActiveContinuous(new ReverseIntakeCommand(
                        intake, shooter, settings.intakeReverseRpm));
        if (shootCommand != null) {
            // LBを離しても、シューターが停止するまでShootCommandが両機構を担当する。
            new Trigger(() -> {
                MechanismMode mode = getMechanismMode();
                return mode == MechanismMode.SHOOT || mode == MechanismMode.SHOOT_STOPPING;
            }).whileActiveContinuous(shootCommand);
        }
        new Trigger(() -> getMechanismMode() == MechanismMode.COLLECT)
                .whileActiveContinuous(new CollectCommand(
                        intake, shooter, settings.intakeCollectRpm));
    }
}
