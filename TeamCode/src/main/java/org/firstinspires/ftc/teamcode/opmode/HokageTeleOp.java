package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.hardware.Gamepad;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.DriveStick;
import org.firstinspires.ftc.teamcode.biobuzz27.drive.FieldDriveCommand;
import org.firstinspires.ftc.teamcode.biobuzz27.shoot.ShootCommand;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.TagLook;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.HokageRobot;
import org.firstinspires.ftc.teamcode.robot.FieldMap;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Drive;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Shooter;

/**
 * 手動操縦。赤と青の入口は TeleOpRed / TeleOpBlue。
 *
 * <pre>
 * コントローラーは1台だけ（1人で操縦する）。
 *
 * いつもの操作
 *   左スティック 移動（操縦者から見た向き）   右スティック左右 旋回   LT 低速
 *   LB 押す間 発射    RT 押す間 強制発射（準備の確認をとばす）
 *      LBを押した時にタグが見えていなければ、見える向きまで車体が自動で回ってから撃つ。スティックを動かすか離すとやめる
 *      LBかRTを押している間は、押されても元の位置と向きへ戻る。スティックを動かすとやめ、離した所が新しい位置になる
 *   RB インテーク ON/OFF    B 押す間 逆転    Y 腕の上げ下げ
 *   十字左右 狙いを1°ずらす    十字上下 回転数を50ずつ変える
 *   A 撃つ側を反対にする    START 撃つ側をタグの判断に戻す
 *   X 止まってタグで位置を合わせる
 * BACKを押している間だけ変わる操作（準備と補助）。スティック、LT、LB、RTはいつもと同じ
 *   BACK+X 今の向きをタレットの正面にする    BACK+RB 自分の角に置いた時の位置に合わせる
 *   BACK+十字左右 タレットを手動でゆっくり回す（離してもその向きのまま）    BACK+A タレットを自動に戻す
 *   BACK+Y 固定撃ち ON/OFF    BACK+B 狙いの補正を0に戻す
 * </pre>
 * STARTは組み合わせに使わない。START+A と START+B は、Driver Stationがパッドの登録に使うため。
 * 走行、回収、発射、腕は同時に使える。
 * 腕は、STARTした時に1回だけ自動で「上」へ動く。その後はYだけで動く。
 * タレットは、STARTの直後からいつも自動でHIVEを向く。発射ボタンは撃つことだけを決める。
 */
abstract class HokageTeleOp extends CommandOpMode {
    private final Alliance alliance;
    private final Gamepad last = new Gamepad(); // 1周前のボタン。押した瞬間を見分ける
    private final DriveStick stick = new DriveStick(Drive.STICK_DEADBAND, Drive.SLOW_FACTOR,
            Drive.MOVE_RAMP_PER_S, Drive.TURN_RAMP_PER_S);
    private HokageRobot robot;
    private FieldDriveCommand driving;
    private TagLook look;
    private boolean reversing, started;

    HokageTeleOp(Alliance alliance) {
        this.alliance = alliance;
    }

    @Override
    public void initialize() {
        robot = createRobot();

        driving = new FieldDriveCommand(robot.drive, stick::right, stick::forward, this::turn,
                Drive.MANUAL_SPEED_MPS, Drive.MANUAL_TURN_RAD_PER_S, 0, robot::headingFresh, () -> false)
                .drivenFacing(Math.toRadians(alliance == Alliance.RED ? Drive.RED_DRIVER_FACES_DEG : Drive.BLUE_DRIVER_FACES_DEG))
                .holdingWith(robot.hold());
        ShootCommand shooting = new ShootCommand(robot.launcher(), System::nanoTime,
                () -> gamepad1.left_bumper, () -> gamepad1.right_trigger > .5, now -> robot.aim(), robot::feedback)
                .alwaysAiming().waitingWhile(() -> look != null && look.looking());
        // 先に入れた方から動く。発射でエラーが出ても走れるように、走行を先にする。
        schedule(driving, shooting);
    }

    HokageRobot createRobot() {
        return new HokageRobot(hardwareMap, alliance, new FieldMap(alliance).teleOpStart(), false);
    }

    /** STARTの前。モーターは動かさず、センサーと設定だけ確かめる。 */
    @Override
    public void initialize_loop() {
        robot.readSensors();
        setupButtons();
        rememberButtons();
        robot.show(telemetry);
        telemetry.update();
    }

    @Override
    public void run() {
        if (!started) {
            // OpModeが変わるとサーボの力が抜けるので、STARTで1回だけ腕を「上」へ送る。インテークのONでは動かさない。
            started = true;
            setArm(true);
        }
        robot.readSensors();
        stick.update(System.nanoTime(), -gamepad1.left_stick_y, gamepad1.left_stick_x, -gamepad1.right_stick_x,
                gamepad1.left_trigger > .5);
        setupButtons();
        driverButtons();
        rememberButtons();
        look = robot.lookForTags(gamepad1.left_bumper && gamepad1.right_trigger <= .5 && !driverMoves() && !robot.isShooting());
        robot.holdPosition((gamepad1.left_bumper || gamepad1.right_trigger > .5) && !driverMoves());
        // 左が正。両方押している時は動かさない。
        if (gamepad1.back && gamepad1.dpad_left != gamepad1.dpad_right) robot.turnTurretByHand(gamepad1.dpad_left ? 1 : -1);
        robot.runSafely(super::run, isStopRequested());
        robot.writeOutputs();

        if (driving.usesRobotBasis()) telemetry.addLine("⚠ 位置が不明: スティックの上 = 機体の前");
        robot.show(telemetry);
        telemetry.update();
    }

    /** 操縦者が走行か旋回をしているか。この間は、いつも操縦者の操作だけを使う。 */
    private boolean driverMoves() {
        return stick.forward() != 0 || stick.right() != 0 || stick.turn() != 0;
    }

    /** 旋回の指令(-1〜1)。操縦者が動かしていない間だけ、タグを見るための旋回を使う。 */
    private double turn() {
        return driverMoves() || look == null ? stick.turn() : look.turnRate() / Drive.MANUAL_TURN_RAD_PER_S;
    }

    /** STARTの後に使うボタン。BACKを押している間は、同じボタンが準備と補助の操作になる。 */
    private void driverButtons() {
        // 逆転は「BACKなしでBを押した時」に始まり、Bを離すまで続く。BACK+Bの後でBACKを先に離しても逆転しない。
        reversing = gamepad1.b && (reversing || !last.b && !gamepad1.back);
        robot.intakeFeed.setReverse(reversing);

        if (gamepad1.back) {
            if (gamepad1.b && !last.b) robot.clearTrim();
            if (gamepad1.y && !last.y) robot.togglePreset();
            if (gamepad1.a && !last.a && !gamepad1.start) robot.followHive();
            return;
        }
        if (gamepad1.right_bumper && !last.right_bumper) robot.intakeFeed.setCollect(!robot.intakeFeed.collectOn());
        if (gamepad1.y && !last.y) setArm(!robot.armUp());

        if (gamepad1.dpad_left && !last.dpad_left) robot.trimAim(Shooter.TRIM_BEARING_DEG, 0);
        if (gamepad1.dpad_right && !last.dpad_right) robot.trimAim(-Shooter.TRIM_BEARING_DEG, 0);
        if (gamepad1.dpad_up && !last.dpad_up) robot.trimAim(0, Shooter.TRIM_RPM);
        if (gamepad1.dpad_down && !last.dpad_down) robot.trimAim(0, -Shooter.TRIM_RPM);
    }

    void setArm(boolean up) {
        robot.setArm(up);
    }

    /** 位置、撃つ側、タレットの正面。STARTの前でも後でも直せる。 */
    private void setupButtons() {
        if (gamepad1.start && !last.start) robot.hiveSide.useTags();
        if (gamepad1.back) {
            if (gamepad1.x && !last.x) robot.setTurretFront();
            if (gamepad1.right_bumper && !last.right_bumper) robot.resetPosition(robot.field.cornerPose());
            return;
        }
        // START+A はパッドの登録操作なので、撃つ側は変えない。
        if (gamepad1.a && !last.a && !gamepad1.start) robot.hiveSide.flipByDriver();
        if (gamepad1.x && !last.x) robot.requestTagReset();
    }

    private void rememberButtons() {
        last.copy(gamepad1);
    }

    @Override
    public void end() {
        if (robot != null) robot.stop();
    }
}
