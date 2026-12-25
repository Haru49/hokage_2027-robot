package org.firstinspires.ftc.teamcode.robot;

import static org.junit.Assert.*;

import com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple.Direction;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.lang.reflect.Proxy;
import java.util.ArrayList;
import org.junit.Test;

public class SpeedMotorTest {
    private Direction direction = Direction.FORWARD;
    private double power;

    /** 本物と同じように、向きの設定がREVERSEならカウントの符号も反対になるモーター。 */
    private final DcMotorEx motor = (DcMotorEx) Proxy.newProxyInstance(getClass().getClassLoader(), new Class<?>[] {DcMotorEx.class},
            (proxy, method, args) -> {
                switch (method.getName()) {
                    case "setDirection": direction = (Direction) args[0]; return null;
                    case "setPower": power = (double) args[0]; return null;
                    case "getCurrentPosition": return direction == Direction.REVERSE ? -191 : 191;
                    default: throw new AssertionError("出力が無効なのに呼んだ: " + method.getName());
                }
            });

    @Test public void directionAppliesToTheCountsEvenWhileOutputsAreOff() {
        HardwareMap map = new HardwareMap(null, null) {
            @Override public <T> T tryGet(Class<? extends T> type, String name) {
                return type.cast(motor);
            }
        };
        SpeedMotor turret = new SpeedMotor(map, "turret", Direction.REVERSE, ZeroPowerBehavior.BRAKE, null, new ArrayList<>(), false);
        assertEquals(-191, turret.ticks(), 0);
        turret.setPower(1);
        assertEquals("出力は無効のまま", 0, power, 0);
    }
}
