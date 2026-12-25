package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import java.util.List;

/** 電池の電圧。Hubが測った値を使うので、部品も配線も要らない。読めない時は12 Vと考える。 */
final class Battery {
    // 読むたびにHubと1往復するので、毎周は読まない。
    private static final long READ_EVERY = 250 * RobotConstants.MS;
    private static final double LOWEST = 8, HIGHEST = 15; // これの外の値は、読み間違いとして使わない

    private final List<VoltageSensor> sensors;
    private double volts = 12;
    private long readAt;

    Battery(HardwareMap map) {
        sensors = map.getAll(VoltageSensor.class);
    }

    void read(long now) {
        if (sensors.isEmpty() || readAt != 0 && now - readAt < READ_EVERY) return;
        double measured = sensors.get(0).getVoltage();
        if (measured > LOWEST && measured < HIGHEST) volts = readAt == 0 ? measured : volts + .5 * (measured - volts);
        readAt = now;
    }

    double volts() {
        return volts;
    }
}
