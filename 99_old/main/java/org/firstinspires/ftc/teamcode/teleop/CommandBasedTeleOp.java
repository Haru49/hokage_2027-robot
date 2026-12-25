package org.firstinspires.ftc.teamcode.teleop;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;

import org.firstinspires.ftc.teamcode.hardware.HardwareDriveMotors;
import org.firstinspires.ftc.teamcode.hardware.HardwareRpmMotor;
import org.firstinspires.ftc.teamcode.constants.MechanismSettings;
import org.firstinspires.ftc.teamcode.constants.MechanismConstants;
import org.firstinspires.ftc.teamcode.subsystems.IntakeSubsystem;
import org.firstinspires.ftc.teamcode.subsystems.ShooterSubsystem;

/**
 * SolversLibのCommand-basedで動く初版TeleOp。操作の割り当ては {@link TeleOpRobot}。
 *
 * <p>INIT中はスケジューラーを動かさず、全6モーターを出力ゼロのままにする。
 * OpMode停止時は実行中のCommandをすべて中断し、全6モーターに出力ゼロを指令する。
 */
@TeleOp(name = "旧 Command TeleOp（走行だけ）", group = "HOKAGE")
public class CommandBasedTeleOp extends CommandOpMode {
    private TeleOpRobot robot;
    private HardwareDriveMotors driveMotors;

    @Override
    public void initialize() {
        // 前のOpModeが残したCommand・ボタン割り当てを捨てる
        CommandScheduler.getInstance().reset();

        MechanismSettings settings = MechanismConstants.create();
        driveMotors = new HardwareDriveMotors(hardwareMap);
        robot = new TeleOpRobot(
                gamepad1,
                driveMotors,
                new HardwareRpmMotor(hardwareMap, "intakeMotor", settings.intakeEncoderTicksPerRev),
                new HardwareRpmMotor(hardwareMap, "shootMotor", settings.shooterEncoderTicksPerRev),
                settings);
    }

    @Override
    public void initialize_loop() {
        showStatus("INIT");
    }

    @Override
    public void run() {
        super.run();
        showStatus("RUNNING");
    }

    @Override
    public void end() {
        if (robot != null) {
            robot.stopAll();
        }
    }

    private void showStatus(String opModeState) {
        telemetry.addData("状態", opModeState);
        if (!robot.isMechanismEnabled()) {
            telemetry.addLine("機構: 無効（MechanismConstants の実機値が未設定）");
        }

        telemetry.addData("入力 前進/横/旋回", "%.2f / %.2f / %.2f",
                robot.getForwardInput(), robot.getStrafeInput(), robot.getTurnInput());
        telemetry.addData("入力 RT/LB/RB", "%.2f / %b / %b",
                gamepad1.right_trigger, gamepad1.left_bumper, gamepad1.right_bumper);
        telemetry.addData("足回り 目標モーターRPM", robot.getDrive().getLastMotorRpms());
        telemetry.addData("足回り 実測モーターRPM", driveMotors.getMeasuredMotorRpms());

        IntakeSubsystem intake = robot.getIntake();
        ShooterSubsystem shooter = robot.getShooter();
        telemetry.addData("機構モード", robot.getMechanismMode());
        telemetry.addData("シューター準備完了", robot.isShooterReady());
        telemetry.addData("インテイク 目標/実測RPM", "%.0f / %.0f",
                intake.getTargetRpm(), intake.getMeasuredRpm());
        telemetry.addData("シューター 目標/実測RPM", "%.0f / %.0f",
                shooter.getTargetRpm(), shooter.getMeasuredRpm());
        telemetry.update();
    }
}
