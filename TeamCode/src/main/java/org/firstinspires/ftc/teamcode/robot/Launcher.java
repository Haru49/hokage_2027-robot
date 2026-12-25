package org.firstinspires.ftc.teamcode.robot;

import static java.lang.Math.toRadians;

import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import java.util.List;
import java.util.Map;
import java.util.NavigableMap;
import java.util.TreeMap;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.BallDropWatch;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.FlywheelPower;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.LauncherSubsystem;
import org.firstinspires.ftc.teamcode.biobuzz27.turret.TurretSubsystem;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Hood;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.IntakeFeed;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Shooter;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Turret;

/** 発射に使う実物（タレット、フード、シューター）を、判断をする TurretSubsystem / LauncherSubsystem につなぐ。 */
final class Launcher {
    private static final double TICKS_PER_TURN = SpeedMotor.TICKS_PER_TURN * Turret.MOTOR_TURNS_PER_TURN;
    // カウントの続きかどうかの目印。アプリが動いている間は同じ。
    private static final Object ENCODER = new Object();

    private final SpeedMotor turretMotor, shooterMotor;
    private final boolean outputsEnabled;
    private final HoodServo hood;
    private TurretSubsystem.EncoderSample turretSample;
    private final NavigableMap<Long, Double> turretAngles = new TreeMap<>();
    private double shooterRpm;       // 測った回転数
    private double shooterTargetRpm; // 目標。止めている間は0
    private final Battery battery;
    private final FlywheelPower flywheelPower = new FlywheelPower(Shooter.START_POWER, Shooter.POWER_PER_RPM, Shooter.POWER_PER_RPM_ERROR);
    private final BallDropWatch ballDrop = new BallDropWatch(Shooter.BALL_DROP_RPM, Shooter.RECOVERED_RPM,
            Shooter.NEXT_BALL_TRAVEL, Shooter.LONGEST_SPEED_WAIT);
    private double feedRpm;
    private double frontShiftDeg;
    private double turnBeforeFront; // 正面を決める前に手で回す速さ -1〜1。1周ごとに使って0に戻す

    final TurretSubsystem turret;
    final LauncherSubsystem shooter;

    Launcher(HardwareMap map, List<String> missing, boolean outputsEnabled) {
        this.outputsEnabled = outputsEnabled;
        turretMotor = new SpeedMotor(map, Turret.MOTOR, Turret.DIRECTION, ZeroPowerBehavior.BRAKE, Turret.PIDF, missing, outputsEnabled);
        shooterMotor = new SpeedMotor(map, Shooter.MOTOR, Shooter.DIRECTION, ZeroPowerBehavior.FLOAT, null, missing, outputsEnabled);
        shooterMotor.useOwnControl();
        battery = new Battery(map);
        Servo hoodServo = map.tryGet(Servo.class, Hood.SERVO);
        if (hoodServo == null) missing.add(Hood.SERVO);
        else if (outputsEnabled) hoodServo.setDirection(Hood.DIRECTION);
        hood = new HoodServo(Hood.BOTTOM_POSITION, Hood.commandPerDeg(), Hood.MAX_DEG, Hood.SPEED_DEG_PER_S,
                position -> {
                    if (outputsEnabled && hoodServo != null) hoodServo.setPosition(position);
                });
        readMotors(System.nanoTime());
        // Hubの電源が落ちるとカウントは0に戻る。覚えた正面はもう使えない。
        if (Math.abs(turretSample.ticks - RobotMemory.turretTicks) > TICKS_PER_TURN / 8) {
            RobotMemory.turretFront = null;
            RobotMemory.lastFrontTicks = Double.NaN;
        }

        turret = new TurretSubsystem(RobotMemory.turretFront,
                radiansPerSecond -> {
                    double speed = turretFrontKnown() ? radiansPerSecond : turnBeforeFront * toRadians(Turret.SLOW_DEG_PER_S);
                    turnBeforeFront = 0;
                    turretMotor.setRpm(speed * 60 / (2 * Math.PI) * Turret.MOTOR_TURNS_PER_TURN);
                });
        LauncherSubsystem.Config config = new LauncherSubsystem.Config(IntakeFeed.FEED_RPM, Shooter.RPM_TOLERANCE,
                toRadians(Shooter.HOOD_TOLERANCE_DEG), toRadians(Shooter.TURRET_START_ERROR_DEG),
                toRadians(Shooter.TURRET_PAUSE_ERROR_DEG), Shooter.MIN_HOLD, Shooter.STOP_DELAY)
                .fireAnywayAfter(Shooter.FIRE_ANYWAY_AFTER)
                .overrideSpinUp(Shooter.FORCED_MIN_RPM, Shooter.FORCED_MAX_WAIT)
                .pausingFeedWhile(ballDrop::needsWait);
        shooter = new LauncherSubsystem(config, turret, new LauncherSubsystem.Output() {
            @Override public void feedMotorRpm(double rpm) {
                feedRpm = rpm; // モーターへは IntakeFeedMotor が送る
            }

            @Override public void shooterMotorRpm(double rpm) {
                shooterTargetRpm = rpm; // 出力は driveShooter() が毎周計算する
                if (rpm == 0) shooterMotor.setPower(0);
            }

            @Override public void hoodRadians(Double angle) {
                if (angle != null) hood.setDegrees(Math.toDegrees(angle)); // null の間は今の角度のまま
            }
        });
        recordTurretAngle();
    }

    /** 今の向きをタレットの正面(0°)にする。 */
    void setTurretFront() {
        if (!turretMotor.connected()) return;
        TurretSubsystem.Config config = new TurretSubsystem.Config(toRadians(Turret.MIN_DEG), toRadians(Turret.MAX_DEG),
                SpeedMotor.TICKS_PER_TURN, Turret.MOTOR_TURNS_PER_TURN, 1, toRadians(Turret.MAX_DEG_PER_S),
                toRadians(Turret.DECELERATION_DEG_PER_S2), Turret.GAIN, toRadians(Turret.TOLERANCE_DEG))
                .waitingAtSeam(toRadians(Turret.SEAM_STAY_DEG), toRadians(Turret.SEAM_LEAVE_DEG), Turret.SEAM_WAIT)
                .monitoringStall(outputsEnabled);
        RobotMemory.turretFront = TurretSubsystem.Reference.verified(config, turretSample, TICKS_PER_TURN / (2 * Math.PI),
                toRadians(Turret.MIN_DEG - 10), toRadians(Turret.MAX_DEG + 10), toRadians(Turret.SLOW_DEG_PER_S),
                Turret.MAX_SAMPLE_AGE, Turret.STALL_TIME, Turret.MAX_SAMPLE_AGE);
        turret.useReference(RobotMemory.turretFront);
        frontShiftDeg = shiftDegrees(RobotMemory.lastFrontTicks, turretSample.ticks);
        RobotMemory.lastFrontTicks = turretSample.ticks;
        turretAngles.clear();
        recordTurretAngle();
    }

    /** 前回の正面から何度動いたか。前回が無ければ0。 */
    static double shiftDegrees(double lastTicks, double ticks) {
        return Double.isNaN(lastTicks) ? 0 : (ticks - lastTicks) * 360 / TICKS_PER_TURN;
    }

    double frontShiftDeg() {
        return frontShiftDeg;
    }

    boolean turretFrontKnown() {
        return RobotMemory.turretFront != null;
    }

    /** 1周に1回、発射の判断が終わった後に呼ぶ。測った回転数から、シューターの出力を決めて送る。 */
    void driveShooter() {
        shooterMotor.setPower(flywheelPower.power(shooterTargetRpm, shooterRpm, battery.volts()));
    }

    /** ほかのモーターも回って電池が下がっても、球で落ちた後にすぐ戻せる回転数の上限。11 Vなら約5100。 */
    double easyRpm() {
        return flywheelPower.fastestRpm(Math.min(Shooter.PLANNED_VOLTS, battery.volts())) - Shooter.SPARE_RPM;
    }

    /** 今の電圧で、全開にして保てる一番速い回転数。12 Vで約5820、11 Vで約5300。 */
    double fastestRpm() {
        return flywheelPower.fastestRpm(battery.volts());
    }

    void read(long now) {
        readMotors(now);
        battery.read(now);
        ballDrop.update(now, shooterTargetRpm, shooterRpm);
        recordTurretAngle();
    }

    private void readMotors(long now) {
        double ticks = turretMotor.ticks();
        turretSample = new TurretSubsystem.EncoderSample(System.nanoTime(), ticks, ENCODER);
        shooterRpm = shooterMotor.measuredRpm();
        hood.update(now);
    }

    private void recordTurretAngle() {
        double angle = turretRadians();
        if (!Double.isFinite(angle)) {
            turretAngles.clear();
            return;
        }
        long captured = turretSample.captureNanos;
        turretAngles.put(captured, angle);
        Long boundary = turretAngles.floorKey(captured - RobotConstants.Camera.MAX_AGE);
        if (boundary != null) turretAngles.headMap(boundary, false).clear();
    }

    /** エンコーダーの有限可動角を線形補間する。±180°を折り返して補間しない。 */
    double turretAngleAt(long capture) {
        Map.Entry<Long, Double> before = turretAngles.floorEntry(capture);
        Map.Entry<Long, Double> after = turretAngles.ceilingEntry(capture);
        if (before == null || after == null) return Double.NaN;
        long gap = after.getKey() - before.getKey();
        if (gap == 0) return before.getValue();
        if (gap > Turret.MAX_SAMPLE_AGE) return Double.NaN;
        double fraction = (capture - before.getKey()) / (double) gap;
        return before.getValue() + fraction * (after.getValue() - before.getValue());
    }

    void invalidateFeedback() {
        turretSample = null;
        turretAngles.clear();
        shooterRpm = Double.NaN;
    }

    /** 球の色を見るセンサーは無いので、いつも「分からない」。分からない球は止めずに撃つ。 */
    LauncherSubsystem.Feedback feedback(double chassisTurnRate) {
        return new LauncherSubsystem.Feedback(turretSample, toRadians(hood.estimatedDegrees()), shooterRpm,
                LauncherSubsystem.Ball.UNKNOWN, chassisTurnRate);
    }

    /** 発射の準備中、発射中、離してからシューターが止まるまで。 */
    boolean active() {
        return shooter.phase() != LauncherSubsystem.Phase.IDLE;
    }

    double feedRpm() {
        return feedRpm;
    }

    /** 今のタレットの角度[rad]。正面が決まっていなければ NaN。 */
    double turretRadians() {
        return turret.angleRadians(turretSample);
    }

    /** 正面を決める前に、タレットをゆっくり手で合わせる。input は -1〜1、左が正。 */
    void turnBeforeFrontIsKnown(double input) {
        turnBeforeFront = input;
    }

    void remember() {
        if (turretMotor.connected() && turretSample != null) RobotMemory.turretTicks = turretSample.ticks;
    }

    /** 実機でシューターを合わせる時に見る1行。 */
    String describeShooter() {
        String last = Double.isNaN(ballDrop.lastDropRpm()) ? "まだ撃っていない"
                : String.format("最後の1発で -%.0f rpm、%.2f 秒で戻った", ballDrop.lastDropRpm(), ballDrop.lastRecoverySeconds());
        String limit = shooterTargetRpm > fastestRpm() ? "⚠ 電池が足りない。近づく。" : "";
        return String.format("%s目標 %.0f / 今 %.0f rpm  %s  電池 %.1f V（%.0f rpmまで保てる）", limit, shooterTargetRpm, shooterRpm, last,
                battery.volts(), fastestRpm());
    }

    String describe() {
        return String.format("タレット %s  シューター %.0f rpm  フード約%.0f°",
                turretFrontKnown() ? String.format("%.0f°", Math.toDegrees(turretRadians())) : "正面が未設定", shooterRpm, hood.estimatedDegrees());
    }
}
