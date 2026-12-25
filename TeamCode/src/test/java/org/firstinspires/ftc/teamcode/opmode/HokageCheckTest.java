package org.firstinspires.ftc.teamcode.opmode;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Gamepad;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.lang.reflect.Field;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import java.util.Collections;
import java.util.HashMap;
import java.util.List;
import java.util.Map;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;
import org.junit.After;
import org.junit.Test;

/** 代用の部品で「Hokage 点検」を最初から最後まで動かす。実機の手順書（docs/robot/実機の手順.md）と同じ順にボタンを押す。 */
public class HokageCheckTest {
    private static final String[] MOTORS = {"frontLeft", "frontRight", "rearLeft", "rearRight", "intakeMotor", "shootMotor", "turret"};
    private static final double BATTERY = 12.6;

    private final Map<String, Double> commanded = Collections.synchronizedMap(new HashMap<>());
    private final Map<String, Object> devices = new HashMap<>();
    private final List<Throwable> failures = Collections.synchronizedList(new ArrayList<>());
    private volatile String screen = "";      // 画面に最後に出た全部の行
    private volatile Runnable whileShowing;   // 画面を出している間に1回だけすること
    private final Map<String, Object> stopping = Collections.synchronizedMap(new HashMap<>()); // 力を抜いた時の止まり方
    private volatile int screens;             // 画面を出し直した回数
    private volatile int yawResets, imuSettings;
    private HokageCheck check;
    private Thread running;

    private final HardwareMap hardware = new HardwareMap(null, null) {
        @Override public <T> T tryGet(Class<? extends T> type, String name) {
            Object device = devices.get(name);
            return type.isInstance(device) ? type.cast(device) : null;
        }

        @Override public <T> List<T> getAll(Class<? extends T> type) {
            List<T> all = new ArrayList<>();
            for (Object device : devices.values()) if (type.isInstance(device)) all.add(type.cast(device));
            return all;
        }
    };

    private void add(Class<?> type, String name) {
        devices.put(name, Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {type}, (proxy, method, args) -> {
            switch (method.getName()) {
                case "setPower":
                case "setPosition":
                    commanded.put(name, ((Number) args[0]).doubleValue());
                    return null;
                // シューターは「出力 = .08 + .00016 × 回転数」（12 Vの時）で回るモーター。点検が同じ2つの値を出せるかを見る。
                case "getVelocity":
                    double power = commanded.getOrDefault(name, 0.0);
                    return power == 0 ? 0.0 : (power * BATTERY / 12 - .08) / .00016 * 28 / 60;
                case "getCurrentPosition": return 304;
                case "setZeroPowerBehavior": stopping.put(name, args[0]); return null;
                case "getVoltage": return BATTERY;
                case "initialize": imuSettings++; return true;
                case "resetYaw": yawResets++; return null;
                case "getRobotYawPitchRollAngles": return new YawPitchRollAngles(AngleUnit.DEGREES, 90, 0, 0, 0);
                case "hashCode": return System.identityHashCode(proxy);
                case "equals": return proxy == args[0];
                default: return null;
            }
        }));
    }

    private void addAll() {
        for (String motor : MOTORS) add(DcMotorEx.class, motor);
        add(Servo.class, "hoodServo");
        add(Servo.class, "arm");
        add(IMU.class, "imu");
        add(VoltageSensor.class, "battery");
    }

    private void start() throws Exception {
        check = new HokageCheck();
        check.hardwareMap = hardware;
        check.gamepad1 = new Gamepad();
        StringBuilder lines = new StringBuilder();
        check.telemetry = (Telemetry) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {Telemetry.class},
                (proxy, method, args) -> {
                    if (method.getName().equals("addLine")) lines.append(args[0]).append('\n');
                    if (method.getName().equals("addData")) {
                        // 書式の間違いも実機と同じように見つけるため、本当に文字にする。
                        Object value = args.length == 3 ? String.format((String) args[1], (Object[]) args[2]) : args[1];
                        lines.append(args[0]).append(": ").append(value).append('\n');
                    }
                    if (method.getName().equals("update")) {
                        screen = lines.toString();
                        lines.setLength(0);
                        screens++;
                        Runnable task = whileShowing;
                        whileShowing = null;
                        if (task != null) task.run();
                    }
                    return method.getReturnType() == boolean.class ? (Object) false : null;
                });
        running = new Thread(() -> {
            try {
                check.runOpMode();
            } catch (Throwable failure) {
                failures.add(failure);
            }
        });
        set("isStarted", true);
        running.start();
        waitForScreen();
    }

    private void set(String name, boolean value) throws Exception {
        Field field = OpMode.class.getSuperclass().getDeclaredField(name);
        field.setAccessible(true);
        field.setBoolean(check, value);
    }

    /**
     * 今のボタンで1周まわるまで待つ。画面を出した少し後、点検が休んでいる間(20 ms)に戻るので、次のボタンは必ず次の周で読まれる。
     * 実機では周の途中でもボタンの値が変わる。それは aButtonPressedWhileTheScreenIsSentIsNotLost で試す。
     */
    private void waitForScreen() throws Exception {
        int before = screens;
        for (long end = System.nanoTime() + 5_000_000_000L; screens == before; Thread.sleep(1)) {
            assertEquals(Collections.emptyList(), failures);
            assertTrue("画面が止まった", System.nanoTime() < end);
        }
        Thread.sleep(3);
    }

    private void hold(String button, boolean pressed) throws Exception {
        Gamepad.class.getField(button).setBoolean(check.gamepad1, pressed);
        waitForScreen();
    }

    private void press(String button, int times) throws Exception {
        for (int i = 0; i < times; i++) {
            hold(button, true);
            hold(button, false);
        }
    }

    private void shows(String text) {
        assertTrue("「" + text + "」が画面に無い:\n" + screen, screen.contains(text));
    }

    @After public void stop() throws Exception {
        if (running == null) return;
        set("stopRequested", true);
        running.join(5000);
        assertFalse("STOPで終わる", running.isAlive());
        assertEquals(Collections.emptyList(), failures);
    }

    @Test public void everyPartCanBeCheckedInTheOrderOfTheGuide() throws Exception {
        addAll();
        start();
        assertFalse("始めただけではフードは動かない", commanded.containsKey("hoodServo"));
        assertFalse("始めただけでは腕は動かない", commanded.containsKey("arm"));
        for (int i = 0; i < MOTORS.length; i++) {
            shows((i + 1) + "/10  " + MOTORS[i]);
            shows("304");
            hold("a", true);
            for (String motor : MOTORS) assertEquals(motor, motor.equals(MOTORS[i]) ? .2 : 0, commanded.get(motor), 0);
            hold("a", false);
            hold("b", true);
            assertEquals(-.2, commanded.get(MOTORS[i]), 0);
            hold("b", false);
            assertEquals("離すと止まる", 0, commanded.get(MOTORS[i]), 0);
            if (MOTORS[i].equals("shootMotor")) {
                hold("x", true);
                assertEquals(.4, commanded.get("shootMotor"), 0);
                hold("x", false);
                hold("y", true);
                assertEquals(.8, commanded.get("shootMotor"), 0);
                hold("y", false);
                shows("START_POWER = 0.080   POWER_PER_RPM = 1.600e-04");
            }
            press("dpad_right", 1);
        }

        // フード: Yで一番下の値。その前の十字キーは効かない。
        shows("8/10  hoodServo");
        press("dpad_up", 1);
        assertFalse(commanded.containsKey("hoodServo"));
        press("y", 1);
        assertEquals(0, commanded.get("hoodServo"), 1e-9);
        press("dpad_up", 3);
        hold("left_bumper", true);
        press("dpad_up", 2);
        hold("left_bumper", false);
        assertEquals(.017, commanded.get("hoodServo"), 1e-9);
        press("x", 1);
        shows("BOTTOM_POSITION = 0.017   INCREASING_RAISES = true");
        press("dpad_up", 20);
        press("b", 1);
        shows("一番上の記録: 0.117   下からサーボ 162°");
        press("a", 1);
        shows("INCREASING_RAISES = false");

        press("dpad_right", 1);
        shows("9/10  arm");
        assertFalse("選んだだけでは動かない", commanded.containsKey("arm"));
        press("y", 1);
        assertEquals(.5, commanded.get("arm"), 1e-9);
        press("dpad_up", 4);
        press("x", 1);
        press("dpad_down", 8);
        press("b", 1);
        shows("UP_POSITION = 0.520   DOWN_POSITION = 0.480");

        press("dpad_right", 1);
        shows("10/10  imu");
        shows("向き: 90.0°");
        int resets = yawResets, settings = imuSettings;
        press("x", 1);
        assertEquals(resets + 1, yawResets);
        for (int i = 0; i < 6; i++) { // ロゴ6通りと、それぞれのUSBを試しても落ちない
            press("dpad_up", 1);
            press("dpad_down", 4);
        }
        assertEquals(settings + 30, imuSettings);

        press("dpad_right", 1);
        shows("1/10  frontLeft");
        press("dpad_left", 1);
        shows("10/10  imu");
    }

    @Test public void aButtonPressedWhileTheScreenIsSentIsNotLost() throws Exception {
        addAll();
        start();
        whileShowing = () -> check.gamepad1.dpad_right = true;
        waitForScreen();
        waitForScreen();
        waitForScreen();
        shows("2/10  frontRight");
    }

    @Test public void motorsBrakeWhenReleasedAndThenTurnFreelyByHand() throws Exception {
        addAll();
        start();
        for (String motor : MOTORS) assertEquals(motor, ZeroPowerBehavior.FLOAT, stopping.get(motor));
        hold("a", true);
        assertEquals(ZeroPowerBehavior.BRAKE, stopping.get("frontLeft"));
        assertEquals(ZeroPowerBehavior.FLOAT, stopping.get("turret"));
        hold("a", false);
        assertEquals("離してすぐはブレーキ", ZeroPowerBehavior.BRAKE, stopping.get("frontLeft"));
        Thread.sleep(550);
        waitForScreen();
        waitForScreen();
        assertEquals("その後は手で軽く回せる", ZeroPowerBehavior.FLOAT, stopping.get("frontLeft"));
    }

    @Test public void warnsWhenTheHoodCannotReachItsTop() throws Exception {
        String warning = "フードが上まで動かない設定";
        addAll();
        start();
        press("dpad_right", 7);
        press("y", 1);
        assertFalse(screen, screen.contains(warning));
        press("a", 1); // 0.000が一番下なのに、減らすと上がる設定
        shows(warning);
        press("dpad_up", 30); // 逆向きのサーボの手順どおり、0.150を一番下にする
        press("x", 1);
        assertFalse(screen, screen.contains(warning));
    }

    @Test public void missingPartsAreReportedAndDoNotStopTheCheck() throws Exception {
        start();
        for (int i = 0; i < 10; i++) {
            shows((i + 1) + "/10");
            shows("⚠ この名前の部品が見つからない");
            for (String button : new String[] {"a", "b", "x", "y", "dpad_up", "dpad_down"}) press(button, 1);
            press("dpad_right", 1);
        }
        assertTrue(commanded.isEmpty());
    }
}
