package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.LogoFacingDirection;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot.UsbFacingDirection;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.List;
import java.util.Locale;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.firstinspires.ftc.teamcode.robot.RobotConstants;

/**
 * 点検用。部品を1個ずつゆっくり動かして、名前・向き・サーボの位置を確かめる。
 * 結果は RobotConstants に書く。手順は docs/robot/実機の手順.md。
 *
 * <pre>
 * 十字左右 部品を選ぶ
 * モーター A 正の向き（押す間）   B 逆の向き（押す間）   どちらも弱い力
 * シューター  X 出力0.4で回す（押す間）   Y 出力0.8で回す（押す間）   両方3秒ずつで、RobotConstantsに書く値が出る
 * サーボ   Y 今の値を送る   十字上下 0.005ずつ変える（Yを押した後）。LBを押しながらだと0.001ずつ
 * フード   X 今の値を「一番下(0°)」として記録   B 今の値を「一番上」として記録   A 上がる向きの設定を逆にして試す
 * 腕       X 今の値を「上」として記録   B 今の値を「下」として記録（画面に出すだけ。RobotConstantsへ書き写す）
 * IMU      X 向きを0°にする   十字上 ロゴの向きの設定を次へ   十字下 USBの向きの設定を次へ（試すだけ。保存しない）
 * </pre>
 */
@TeleOp(name = "Hokage 点検", group = "HOKAGE")
public final class HokageCheck extends LinearOpMode {
    private static final double GENTLE_POWER = .2, SERVO_STEP = .005, FINE_SERVO_STEP = .001;
    // 動かした後、これだけの間はブレーキで止め、その後は手で軽く回せるようにする。
    private static final long COAST_AFTER = 500 * RobotConstants.MS;
    private static final int SHOOTER = 5; // NAMES の中の番号

    private static final String[] NAMES = {
            RobotConstants.Drive.FRONT_LEFT, RobotConstants.Drive.FRONT_RIGHT,
            RobotConstants.Drive.REAR_LEFT, RobotConstants.Drive.REAR_RIGHT,
            RobotConstants.IntakeFeed.MOTOR, RobotConstants.Shooter.MOTOR, RobotConstants.Turret.MOTOR,
            RobotConstants.Hood.SERVO, RobotConstants.Arm.SERVO,
            RobotConstants.HubImu.DEVICE};
    // ギアボックスは4:1で確定（CADの5:1は古い）。違うカウントなら RobotConstants.Drive.GEARBOX を直す。
    private static final String WHEEL = "Aで前へ転がる。手で1回転させると、4:1なら約304カウント、5:1なら約439カウント";
    private static final String[] EXPECTED = {
            WHEEL, WHEEL, WHEEL, WHEEL,
            "Aで球が中へ進む。前ローラーを手で1回転させると約293カウント（5:1）", "Aで球が前へ飛ぶ向き。その後、球を入れずにXを3秒、Yを3秒押す", "Aで左へ回る。左へ90°手で回すと約+191カウント（5:1）",
            "Yで一番下の値へ動く。少しずつ上げて、フードが動き始める所でX、一番上でB", "上と下の値を記録する。最初に0.5へ動くので手を離す",
            "床に平らに置くと前後と左右の傾きが0°に近い。左へ90°回すと向きが約+90°"};
    private static final Direction[] DIRECTIONS = {
            RobotConstants.Drive.LEFT_DIRECTION, RobotConstants.Drive.RIGHT_DIRECTION,
            RobotConstants.Drive.LEFT_DIRECTION, RobotConstants.Drive.RIGHT_DIRECTION,
            RobotConstants.IntakeFeed.DIRECTION, RobotConstants.Shooter.DIRECTION, RobotConstants.Turret.DIRECTION};

    private final Gamepad now = new Gamepad(); // この周のボタン

    @Override
    public void runOpMode() {
        DcMotorEx[] motors = new DcMotorEx[DIRECTIONS.length];
        boolean[] braking = new boolean[motors.length];
        long[] drivenAt = new long[motors.length]; // 最後に動かした時刻
        for (int i = 0; i < motors.length; i++) {
            motors[i] = hardwareMap.tryGet(DcMotorEx.class, NAMES[i]);
            if (motors[i] == null) continue;
            motors[i].setDirection(DIRECTIONS[i]);
            motors[i].setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
            motors[i].setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        }
        int hood = motors.length, arm = hood + 1;
        Servo[] servos = {hardwareMap.tryGet(Servo.class, NAMES[hood]), hardwareMap.tryGet(Servo.class, NAMES[arm])};
        if (servos[0] != null) servos[0].setDirection(RobotConstants.Hood.DIRECTION);
        double[] positions = {RobotConstants.Hood.BOTTOM_POSITION, .5};
        boolean[] sent = {false, false};
        HoodCheck hoodCheck = new HoodCheck();
        double armUp = Double.NaN, armDown = Double.NaN; // 記録した値。まだなら NaN
        ImuCheck imu = new ImuCheck(hardwareMap.tryGet(IMU.class, RobotConstants.HubImu.DEVICE));

        ShooterCheck shooter = new ShooterCheck();

        telemetry.addLine("STARTで点検を始める。車輪を浮かせておく。");
        telemetry.update();
        waitForStart();

        int selected = 0;
        Gamepad last = new Gamepad();
        while (opModeIsActive()) {
            // gamepad1 は周の途中でも書きかわる。周の初めに1回だけ写し、その周は写した方だけを見る。
            // こうすると、画面を出している間に押したボタンも、次の周で「押した瞬間」として見つかる。
            now.copy(gamepad1);
            if (now.dpad_right && !last.dpad_right) selected = (selected + 1) % NAMES.length;
            if (now.dpad_left && !last.dpad_left) selected = (selected + NAMES.length - 1) % NAMES.length;

            for (int i = 0; i < motors.length; i++) {
                double power = i != selected || now.a == now.b ? 0 : now.a ? GENTLE_POWER : -GENTLE_POWER;
                if (i == SHOOTER && i == selected && power == 0) power = shooter.power();
                if (motors[i] == null) continue;
                // 動かす時と、離してすぐは、ブレーキで短く止める。その後は、手で回してカウントを数えられるように力を抜く。
                if (power != 0) drivenAt[i] = System.nanoTime();
                boolean brake = power != 0 || braking[i] && System.nanoTime() - drivenAt[i] < COAST_AFTER;
                if (brake != braking[i]) {
                    motors[i].setZeroPowerBehavior(brake ? DcMotor.ZeroPowerBehavior.BRAKE : DcMotor.ZeroPowerBehavior.FLOAT);
                    braking[i] = brake;
                }
                motors[i].setPower(power);
            }
            telemetry.addData("部品", "%d/%d  %s", selected + 1, NAMES.length, NAMES[selected]);
            telemetry.addData("正しい動き", EXPECTED[selected]);
            if (selected < motors.length) {
                if (motors[selected] == null) telemetry.addLine("⚠ この名前の部品が見つからない");
                else {
                    double rpm = motors[selected].getVelocity() * 60 / 28;
                    telemetry.addData("カウント", "%d   %.0f rpm", motors[selected].getCurrentPosition(), rpm);
                    if (selected == SHOOTER) shooter.step(rpm);
                }
            } else if (selected > arm) {
                imu.step(last);
            } else {
                int s = selected - motors.length;
                if (now.y && !last.y) sent[s] = true;
                double step = now.left_bumper ? FINE_SERVO_STEP : SERVO_STEP;
                if (sent[s] && now.dpad_up && !last.dpad_up) positions[s] += step;
                if (sent[s] && now.dpad_down && !last.dpad_down) positions[s] -= step;
                // 一番下や上の値を探すので、サーボの全部の範囲を送れる。当たる前に、見ている人が止める。
                positions[s] = Math.max(0, Math.min(1, positions[s]));
                if (servos[s] == null) telemetry.addLine("⚠ この名前の部品が見つからない");
                else if (sent[s]) servos[s].setPosition(positions[s]);
                telemetry.addData("サーボの指令値", "%.3f %s", positions[s], sent[s] ? "" : "（まだ送っていない。Yで送る）");
                if (selected == hood) hoodCheck.step(positions[s], sent[s], last);
                if (selected == arm) {
                    // 腕が実際に止まっている所を記録するため、送った後の値だけを受け付ける。
                    if (sent[s] && now.x && !last.x) armUp = positions[s];
                    if (sent[s] && now.b && !last.b) armDown = positions[s];
                    telemetry.addData("記録", "UP_POSITION = %s   DOWN_POSITION = %s", recorded(armUp), recorded(armDown));
                }
            }
            telemetry.update();
            last.copy(now);
            sleep(20);
        }
    }

    /**
     * シューターを弱い出力と強い出力で回し、「出力 = START_POWER + POWER_PER_RPM × 回転数」の2つの値を求める。
     * 直線の上の2点が分かれば、直線が決まるのと同じ。電池が減っていても比べられるように、出力を12 Vの時の値へ直す。
     */
    private final class ShooterCheck {
        private static final double LOW = .4, HIGH = .8;
        private final List<VoltageSensor> batteries = hardwareMap.getAll(VoltageSensor.class);
        private double lowRpm = Double.NaN, lowPower, highRpm = Double.NaN, highPower;

        double power() {
            return now.x == now.y ? 0 : now.x ? LOW : HIGH;
        }

        void step(double rpm) {
            double volts = batteries.isEmpty() ? 12 : batteries.get(0).getVoltage(), power = power();
            // 押している間は書きかえ続ける。離した時の値、つまり一番落ち着いた値が残る。
            if (power == LOW) {
                lowRpm = rpm;
                lowPower = LOW * volts / 12;
            } else if (power == HIGH) {
                highRpm = rpm;
                highPower = HIGH * volts / 12;
            }
            telemetry.addData("電池", "%.2f V", volts);
            telemetry.addData("記録", "0.4で %s rpm   0.8で %s rpm", whole(lowRpm), whole(highRpm));
            if (highRpm > lowRpm + 500) {
                double perRpm = (highPower - lowPower) / (highRpm - lowRpm);
                telemetry.addData("RobotConstantsへ書く", String.format(Locale.US, "START_POWER = %.3f   POWER_PER_RPM = %.3e",
                        lowPower - perRpm * lowRpm, perRpm));
            }
        }

        private String whole(double rpm) {
            return Double.isNaN(rpm) ? "まだ" : String.format(Locale.US, "%.0f", rpm);
        }
    }

    /**
     * フードの一番下(0°)の指令値を探す。今の指令値を角度に直して見せるので、実物の角度と比べられる。
     * 記録は画面に出すだけ。RobotConstants.Hood へ書き写す。
     */
    private final class HoodCheck {
        private double bottom = RobotConstants.Hood.BOTTOM_POSITION, top = Double.NaN;
        private boolean bottomRecorded, increasingRaises = RobotConstants.Hood.INCREASING_RAISES;

        void step(double position, boolean sent, Gamepad last) {
            // サーボが実際に止まっている所を記録するため、送った後の値だけを受け付ける。
            if (sent && now.x && !last.x) {
                bottom = position;
                bottomRecorded = true;
            }
            if (sent && now.b && !last.b) top = position;
            if (now.a && !last.a) increasingRaises = !increasingRaises;

            double hood = hoodDegrees(position);
            telemetry.addData("換算した角度", "フード %.1f°（サーボ %.0f°）", hood, hood * RobotConstants.Hood.SERVO_DEG_PER_HOOD_DEG);
            if (hood > RobotConstants.Hood.MAX_DEG + .05) {
                telemetry.addData("⚠ CADの上限を超えた", "%.0f°まで。当たる音や重さを感じたら、すぐ下げる", RobotConstants.Hood.MAX_DEG);
            }
            // 今の一番下の値と向きのまま上限まで上げた時の指令値。TeleOpの警告と同じ条件。
            double limit = bottom + RobotConstants.Hood.MAX_DEG * commandPerDeg();
            if (limit < 0 || limit > 1) {
                telemetry.addData("⚠ フードが上まで動かない設定", "%.0f°の指令値が %.3f（送れるのは0〜1）。一番下の値(X)か向き(A)を直す",
                        RobotConstants.Hood.MAX_DEG, limit);
            }
            if (hood < -.05) telemetry.addLine("⚠ 一番下より低い値。上がっているのにこれが出るなら、Aで向きを逆にする");
            telemetry.addData("RobotConstantsへ書く", "BOTTOM_POSITION = %s   INCREASING_RAISES = %s",
                    bottomRecorded ? recorded(bottom) : "まだ（今は " + recorded(bottom) + "）", increasingRaises);
            if (!Double.isNaN(top)) {
                double servo = Math.abs(top - bottom) * RobotConstants.Hood.SERVO_DEG_PER_COMMAND;
                telemetry.addData("一番上の記録", "%s   下からサーボ %.0f°。上でのフードの角度を測り、SERVO_DEG_PER_HOOD_DEG = %.0f ÷ 測った角度",
                        recorded(top), servo, servo);
            }
        }

        private double hoodDegrees(double position) {
            return (position - bottom) / commandPerDeg();
        }

        /** フード1°ぶんの指令値。設定の向きではなく、Aで試している向きで決める。 */
        private double commandPerDeg() {
            return Math.abs(RobotConstants.Hood.commandPerDeg()) * (increasingRaises ? 1 : -1);
        }
    }

    private static String recorded(double position) {
        return Double.isNaN(position) ? "まだ" : String.format(Locale.US, "%.3f", position);
    }

    /** Control HubのIMU。Hubの取り付け向きの設定が実物と合っているかを見る。設定を変えて試せる。 */
    private final class ImuCheck {
        private final IMU imu;
        private LogoFacingDirection logo = RobotConstants.HubImu.LOGO;
        private UsbFacingDirection usb = RobotConstants.HubImu.USB;

        ImuCheck(IMU imu) {
            this.imu = imu;
            apply();
        }

        void step(Gamepad last) {
            if (imu == null) {
                telemetry.addLine("⚠ この名前の部品が見つからない");
                return;
            }
            if (now.dpad_up && !last.dpad_up) {
                logo = LogoFacingDirection.values()[(logo.ordinal() + 1) % LogoFacingDirection.values().length];
                while (!possible()) nextUsb();
                apply();
            }
            if (now.dpad_down && !last.dpad_down) {
                do nextUsb(); while (!possible());
                apply();
            }
            if (now.x && !last.x) imu.resetYaw();
            YawPitchRollAngles angles = imu.getRobotYawPitchRollAngles();
            telemetry.addData("向き", "%.1f°（左へ回すと増える）", angles.getYaw(AngleUnit.DEGREES));
            telemetry.addData("傾き", "前後 %.1f°（前を持ち上げると増える）  左右 %.1f°",
                    angles.getPitch(AngleUnit.DEGREES), angles.getRoll(AngleUnit.DEGREES));
            telemetry.addData("試している設定", "LOGO = %s   USB = %s", logo, usb);
        }

        private void nextUsb() {
            usb = UsbFacingDirection.values()[(usb.ordinal() + 1) % UsbFacingDirection.values().length];
        }

        /** ロゴとUSBが同じ向きや反対向きになる組は、実物には無い。 */
        private boolean possible() {
            try {
                new RevHubOrientationOnRobot(logo, usb);
                return true;
            } catch (IllegalArgumentException impossible) {
                return false;
            }
        }

        private void apply() {
            if (imu == null) return;
            imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(logo, usb)));
            imu.resetYaw();
        }
    }
}
