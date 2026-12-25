package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevBlinkinLedDriver;
import com.qualcomm.hardware.rev.RevBlinkinLedDriver.BlinkinPattern;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.function.Consumer;
import java.util.function.LongSupplier;
import org.firstinspires.ftc.teamcode.biobuzz27.aim.AimState;

/** 状態を単色で表示する。構成にLEDがない場合も同じOpModeを使える。 */
final class StatusLight {
    private static final long MIN_CHANGE = 250 * RobotConstants.MS;
    private final Consumer<BlinkinPattern> output;
    private final LongSupplier clock;
    private BlinkinPattern sent;
    private long changedAt;

    static StatusLight from(HardwareMap map, boolean outputsEnabled) {
        RevBlinkinLedDriver driver = outputsEnabled ? map.tryGet(RevBlinkinLedDriver.class, RobotConstants.Light.DEVICE) : null;
        return new StatusLight(driver == null ? null : driver::setPattern, System::nanoTime);
    }

    StatusLight(Consumer<BlinkinPattern> output, LongSupplier clock) {
        this.output = output;
        this.clock = clock;
    }

    void show(AimState state, boolean shotAligned) {
        if (output == null) return;
        long now = clock.getAsLong();
        if (sent == null || now - changedAt >= MIN_CHANGE) set(color(state, shotAligned), now);
    }

    void off() {
        set(BlinkinPattern.BLACK, clock.getAsLong());
    }

    private void set(BlinkinPattern pattern, long now) {
        if (output == null || pattern == sent) return;
        output.accept(pattern);
        sent = pattern;
        changedAt = now;
    }

    static BlinkinPattern color(AimState state, boolean shotAligned) {
        switch (state) {
            case TAG: return shotAligned ? BlinkinPattern.GREEN : BlinkinPattern.AQUA;
            case ODOMETRY: return shotAligned ? BlinkinPattern.GREEN : BlinkinPattern.BLUE;
            case UNSURE: return BlinkinPattern.ORANGE; // そろっていても緑にしない
            case UNWINDING:
            case OUT_OF_REACH: return BlinkinPattern.YELLOW;
            case MANUAL: return BlinkinPattern.WHITE;
            case FIXED: return BlinkinPattern.VIOLET;
            case UNAVAILABLE: return BlinkinPattern.RED;
            default: return BlinkinPattern.BLACK;
        }
    }
}
