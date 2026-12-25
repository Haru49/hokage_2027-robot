package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.seattlesolvers.solverslib.command.CommandOpMode;
import com.seattlesolvers.solverslib.command.CommandScheduler;
import java.lang.reflect.Constructor;
import java.lang.reflect.Method;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Arrays;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.teamcode.biobuzz27.geometry.Pose2d;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;
import org.firstinspires.ftc.teamcode.robot.FieldMap;
import org.firstinspires.ftc.teamcode.robot.HokageRobot;
import org.firstinspires.ftc.teamcode.robot.RobotConstants.Drive;
import org.junit.After;
import org.junit.Test;

/** 偽物のモーターとサーボで、OpModeを最初から最後まで動かす。Pinpointとカメラは「つながっていない」状態。 */
public class HokageTeleOpTest {
    private final Map<String, Double> commanded = new HashMap<>();
    private final Map<String, Double> counts = new HashMap<>();
    private final Map<String, Long> changedAt = new HashMap<>();
    private final Map<String, Object> devices = new HashMap<>();
    private final Map<String, Object> reported = new HashMap<>();
    // 本物の検索はAndroidの部品を使うので、名前と種類だけで探す物に替える。
    private final HardwareMap hardware = new HardwareMap(null, null) {
        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            Object device = devices.get(name);
            return type.isInstance(device) ? type.cast(device) : null;
        }

        @Override public <T> List<T> getAll(Class<? extends T> type) {
            return new ArrayList<>();
        }
    };

    @After public void reset() throws Exception {
        // 前の試験で覚えたタレットの正面を消す。
        Method clear = Class.forName("org.firstinspires.ftc.teamcode.robot.RobotMemory").getDeclaredMethod("clear");
        clear.setAccessible(true);
        clear.invoke(null);
        CommandScheduler.getInstance().reset();
    }

    private void add(Class<? extends HardwareDevice> type, String... names) {
        for (String name : names) devices.put(name, Proxy.newProxyInstance(getClass().getClassLoader(),
                new Class<?>[] {type}, (proxy, method, args) -> {
                    switch (method.getName()) {
                        case "setPower":
                        case "setVelocity":
                        case "setPosition":
                            counts.put(name, count(name));
                            changedAt.put(name, System.nanoTime());
                            commanded.put(name, ((Number) args[0]).doubleValue());
                            return null;
                        case "getVelocity":
                            // 指令どおり回る。シューターだけは出力(0〜1)で動かすので、全開で6000 rpmのモーターとして返す。
                            return commanded.getOrDefault(name, 0.0) * (name.equals("shootMotor") ? 6000 * 28 / 60.0 : 1);
                        case "getCurrentPosition": return (int) Math.round(count(name));
                        case "hashCode": return System.identityHashCode(proxy);
                        case "equals": return proxy == args[0];
                        default: return null;
                    }
                }));
    }

    /** 指令の速さで回り続けた時のカウント。 */
    private double count(String name) {
        return counts.getOrDefault(name, 0.0) + commanded.getOrDefault(name, 0.0)
                * (System.nanoTime() - changedAt.getOrDefault(name, 0L)) / 1e9;
    }

    private <T extends CommandOpMode> T start(T opMode) {
        opMode.hardwareMap = hardware;
        opMode.gamepad1 = new Gamepad();
        opMode.gamepad2 = null; // コントローラーは1台だけ。2台目を読むとここで失敗する
        opMode.telemetry = (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {Telemetry.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("addData") && args.length >= 2) reported.put((String) args[0], args[1]);
                    return method.getReturnType() == boolean.class ? (Object) false : null;
                });
        opMode.initialize();
        opMode.initialize_loop();
        for (double value : commanded.values()) assertEquals("STARTの前は動かない", 0, value, 0);
        opMode.preRun();
        return opMode;
    }

    private static void run(CommandOpMode opMode, int milliseconds) throws InterruptedException {
        for (long end = System.nanoTime() + milliseconds * 1_000_000L; System.nanoTime() < end; Thread.sleep(5)) opMode.run();
    }

    private double value(String name) {
        return commanded.getOrDefault(name, 0.0);
    }

    private HokageRobot mockRobot(Alliance alliance, boolean auto) {
        try {
            Constructor<HokageRobot> constructor = HokageRobot.class.getDeclaredConstructor(
                    HardwareMap.class, Alliance.class, Pose2d.class, boolean.class, boolean.class);
            constructor.setAccessible(true);
            FieldMap field = new FieldMap(alliance);
            return constructor.newInstance(hardware, alliance, auto ? field.autoStart() : field.teleOpStart(), auto, true);
        } catch (ReflectiveOperationException failure) {
            throw new AssertionError(failure);
        }
    }

    private HokageTeleOp mockTeleOp(Alliance alliance) {
        return new HokageTeleOp(alliance) {
            @Override HokageRobot createRobot() { return mockRobot(alliance, false); }
        };
    }

    @Test public void drivesCollectsAndShootsAtTheSameTimeWithoutPinpointAndCameras() throws Exception {
        add(DcMotorEx.class, "frontLeft", "frontRight", "rearLeft", "rearRight", "intakeMotor", "shootMotor", "turret");
        add(Servo.class, "hoodServo", "arm");
        HokageTeleOp opMode = start(mockTeleOp(Alliance.RED));

        opMode.gamepad1.left_stick_y = -1;
        opMode.gamepad1.right_bumper = true;
        run(opMode, 100);
        assertTrue(value("frontLeft") > 0 && value("frontRight") > 0 && value("rearLeft") > 0 && value("rearRight") > 0);
        assertEquals(2500 * 28 / 60.0, value("intakeMotor"), .01);

        opMode.gamepad1.right_bumper = false;
        opMode.gamepad1.left_bumper = true; // タレットの正面が未設定でも、1.5秒待てば撃つ
        run(opMode, 300);
        assertTrue(value("shootMotor") > 0);
        assertEquals("準備中は共用モーターを止める", 0, value("intakeMotor"), 0);
        assertTrue("撃つ準備中も走れる", value("frontLeft") > 0);
        run(opMode, 1400);
        assertEquals(2000 * 28 / 60.0, value("intakeMotor"), .01);

        opMode.gamepad1.left_bumper = false;
        run(opMode, 100);
        assertEquals("離したら球を送らない", 0, value("intakeMotor"), 0);
        run(opMode, 600);
        assertEquals(0, value("shootMotor"), 0);
        assertEquals("回収に戻る", 2500 * 28 / 60.0, value("intakeMotor"), .01);
        assertEquals("腕の位置が未設定なら動かさない", 0, value("arm"), 0);

        opMode.end();
        for (String motor : new String[] {"frontLeft", "rearRight", "intakeMotor", "shootMotor", "turret"}) {
            assertEquals(0, value(motor), 0);
        }
    }

    @Test public void theArmGoesUpOnceAtStartAndThenOnlyWithY() throws Exception {
        List<Boolean> arm = new ArrayList<>();
        HokageTeleOp opMode = start(new HokageTeleOp(Alliance.RED) {
            @Override HokageRobot createRobot() { return mockRobot(Alliance.RED, false); }
            @Override void setArm(boolean up) {
                arm.add(up);
                super.setArm(up);
            }
        });
        assertTrue("STARTの前は動かない", arm.isEmpty());
        opMode.gamepad1.right_bumper = true; // インテークのONでは動かない
        run(opMode, 50);
        assertEquals(Arrays.asList(true), arm);
        opMode.gamepad1.y = true;
        run(opMode, 50);
        opMode.gamepad1.y = false;
        run(opMode, 20);
        opMode.gamepad1.y = true;
        run(opMode, 50);
        assertEquals("Yで下、もう1回で上", Arrays.asList(true, false, true), arm);
        opMode.end();
    }

    @Test public void aRobotWithOnlyTheDriveMotorsStillDrives() throws Exception {
        add(DcMotorEx.class, "frontLeft", "frontRight", "rearLeft", "rearRight");
        HokageTeleOp opMode = start(mockTeleOp(Alliance.BLUE));
        opMode.gamepad1.left_bumper = true;
        opMode.gamepad1.left_stick_x = 1; // 位置が不明なので機体の右へ
        run(opMode, 100);
        assertTrue(value("frontLeft") > 0 && value("frontRight") < 0 && value("rearLeft") < 0 && value("rearRight") > 0);
        opMode.end();
    }

    @Test public void autoFiresThePreloadAndMovesOnWithoutPinpoint() throws Exception {
        add(DcMotorEx.class, "frontLeft", "frontRight", "rearLeft", "rearRight", "intakeMotor", "shootMotor", "turret");
        add(Servo.class, "hoodServo", "arm");
        HokageAuto opMode = start(new HokageAuto(Alliance.RED, AutoPlan.STRONG) {
            @Override HokageRobot createRobot() { return mockRobot(Alliance.RED, true); }
        });
        opMode.gamepad1 = null; // Autoはパッドを読まない
        run(opMode, 3400); // Pinpointが無いので「撃つ向きへ」は1.5秒の時間切れになり、その場で撃つ
        assertEquals(2000 * 28 / 60.0, value("intakeMotor"), .01);
        run(opMode, 2300);
        assertEquals("撃ち終わったら給弾を止める", 0, value("intakeMotor"), 0);
        opMode.end();
    }

    private static final String[] MOTORS = {"frontLeft", "frontRight", "rearLeft", "rearRight", "intakeMotor", "shootMotor", "turret"};

    /** タレットの角度[°]。正面からのカウントから。 */
    private double turretDegrees() {
        return count("turret") / (28 * 5.23 * 125 / 24) * 360;
    }

    @Test public void turretFollowsTheHiveWithoutTheFireButtonAndReportsTheState() throws Exception {
        add(DcMotorEx.class, MOTORS);
        HokageTeleOp opMode = mockTeleOp(Alliance.RED);
        start(opMode);
        run(opMode, 50);
        assertTrue(reported.get("照準").toString().contains("正面が未設定"));
        assertEquals(0, value("turret"), 0);

        opMode.gamepad1.back = true;
        opMode.gamepad1.right_bumper = true; // 角に置いた。HIVEは後ろの方にある
        opMode.gamepad1.x = true; // 今の向きがタレットの正面
        run(opMode, 1800);
        assertTrue("発射ボタンなしで回る " + turretDegrees(), Math.abs(turretDegrees()) > 100);
        assertEquals("タグは見えていない・Pinpointで追尾中", reported.get("照準"));
        assertEquals(0, value("shootMotor"), 0);

        assertEquals("BACK+RBでインテークは動かない", 0, value("intakeMotor"), 0);
        opMode.gamepad1.right_bumper = opMode.gamepad1.x = false;

        double hive = turretDegrees();
        opMode.gamepad1.dpad_right = hive > 0; // 正面の方へ戻す
        opMode.gamepad1.dpad_left = hive < 0;
        run(opMode, 500);
        opMode.gamepad1.dpad_left = opMode.gamepad1.dpad_right = false;
        run(opMode, 300);
        double byHand = turretDegrees();
        assertTrue("手動で動く " + hive + " → " + byHand, Math.abs(byHand - hive) > 5);
        run(opMode, 300);
        assertEquals("離してもその向きのまま", byHand, turretDegrees(), 1.5);
        assertTrue(reported.get("照準").toString().contains("手動"));

        opMode.gamepad1.a = true;
        run(opMode, 900);
        assertEquals("BACK+Aで自動に戻る", hive, turretDegrees(), 2);
        opMode.end();
        assertEquals(0, value("turret"), 0);
    }

    @Test public void turretTurnsByHandBeforeItsFrontIsSet() throws Exception {
        add(DcMotorEx.class, MOTORS);
        HokageTeleOp opMode = start(mockTeleOp(Alliance.RED));
        opMode.gamepad1.back = opMode.gamepad1.dpad_left = true;
        run(opMode, 200);
        assertTrue(value("turret") > 0);
        opMode.gamepad1.dpad_left = false;
        run(opMode, 50);
        assertEquals(0, value("turret"), 0);
        opMode.end();
    }

    @Test public void backChangesTheButtonsButNeverDrivingOrFiring() throws Exception {
        add(DcMotorEx.class, MOTORS);
        add(Servo.class, "hoodServo", "arm");
        HokageTeleOp opMode = start(mockTeleOp(Alliance.RED));
        opMode.gamepad1.back = true;
        opMode.gamepad1.b = true; // 補正を0に戻すだけ。逆転しない
        opMode.gamepad1.left_stick_y = -1;
        opMode.gamepad1.left_bumper = true;
        run(opMode, 100);
        assertTrue("BACKの間も走れる", value("frontLeft") > 0);
        assertTrue("BACKの間も撃つ準備をする", value("shootMotor") > 0);
        assertEquals(0, value("intakeMotor"), 0);
        opMode.gamepad1.back = opMode.gamepad1.left_bumper = false;
        run(opMode, 100);
        assertEquals("BACKを先に離しても逆転しない", 0, value("intakeMotor"), 0);
        opMode.gamepad1.b = false;
        run(opMode, 30);
        opMode.gamepad1.b = true;
        run(opMode, 30);
        assertEquals("Bだけなら逆転", -2000 * 28 / 60.0, value("intakeMotor"), .01);
        opMode.gamepad1.back = true;
        run(opMode, 30);
        assertEquals("逆転の途中でBACKを押しても続く", -2000 * 28 / 60.0, value("intakeMotor"), .01);
        opMode.end();
    }

    @Test public void fullStickDrivesAtTheOneManualSpeedConstant() throws Exception {
        add(DcMotorEx.class, "frontLeft", "frontRight", "rearLeft", "rearRight");
        HokageTeleOp opMode = start(mockTeleOp(Alliance.RED));
        opMode.gamepad1.left_stick_y = -1;
        run(opMode, 900); // 加速が終わるまで
        double rpm = Drive.MANUAL_SPEED_MPS * 60 * Drive.MOTOR_TURNS_PER_WHEEL_TURN / (Math.PI * Drive.WHEEL_DIAMETER_M);
        assertEquals(1.5, Drive.MANUAL_SPEED_MPS, 0);
        assertEquals(rpm * 28 / 60, value("frontLeft"), 1);
        opMode.gamepad1.left_stick_x = 1; // 斜め45°。メカナムは対角の2輪だけが、進む速さの√2倍で回る
        run(opMode, 900);
        assertEquals("斜めも同じ最高速度", rpm * Math.sqrt(2) * 28 / 60, value("frontLeft"), 1);
        assertEquals(0, value("frontRight"), 1);
        opMode.end();
    }

    @Test public void registeredOpModesLeaveActuatorOutputsOff() {
        add(DcMotorEx.class, MOTORS);
        add(Servo.class, "hoodServo", "arm");
        TeleOpRed teleOp = start(new TeleOpRed());
        teleOp.gamepad1.left_stick_y = -1;
        teleOp.gamepad1.left_bumper = true;
        teleOp.gamepad1.y = true;
        teleOp.run();
        teleOp.end();
        CommandScheduler.getInstance().reset();
        AutoBlue auto = start(new AutoBlue());
        auto.run();
        auto.end();
        for (double value : commanded.values()) assertEquals("実機入口から非ゼロの指令を出さない", 0, value, 0);
        assertFalse(commanded.containsKey("hoodServo"));
        assertFalse(commanded.containsKey("arm"));
    }
}
