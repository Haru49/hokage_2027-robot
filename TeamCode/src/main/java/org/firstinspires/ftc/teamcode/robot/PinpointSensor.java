package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.DeviceStatus;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver.EncoderDirection;
import com.qualcomm.robotcore.hardware.HardwareMap;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.biobuzz27.localization.LocalizationInputs.PinpointSample;

/** goBILDA Pinpoint（走行距離と向き）。読めない周は null を返し、呼ぶ側は最後の位置を使い続ける。 */
final class PinpointSensor {
    private final GoBildaPinpointDriver device;
    private DeviceStatus status;

    PinpointSensor(HardwareMap map, List<String> missing) {
        device = map.tryGet(GoBildaPinpointDriver.class, RobotConstants.Pinpoint.DEVICE);
        if (device == null) missing.add(RobotConstants.Pinpoint.DEVICE);
        configure();
    }

    /** 電源が落ちると設定も消えるので、値が飛んだ時にもう一度呼ぶ。位置は変えない。 */
    void configure() {
        if (device == null) return;
        device.setOffsets(RobotConstants.Pinpoint.X_POD_LEFT_MM, RobotConstants.Pinpoint.Y_POD_FORWARD_MM, DistanceUnit.MM);
        device.setEncoderResolution(GoBildaPinpointDriver.GoBildaOdometryPods.goBILDA_4_BAR_POD);
        device.setEncoderDirections(direction(RobotConstants.Pinpoint.X_POD_REVERSED),
                direction(RobotConstants.Pinpoint.Y_POD_REVERSED));
    }

    /** ジャイロの0点を取り直す。機体を止めたINITの時だけ呼ぶ。 */
    void calibrate() {
        if (device != null) device.resetPosAndIMU();
    }

    PinpointSample read() {
        if (device == null) return null;
        long start = System.nanoTime();
        device.update();
        long sampled = start + (System.nanoTime() - start) / 2;
        status = device.getDeviceStatus();
        if (status != DeviceStatus.READY) return null;
        return new PinpointSample(sampled, device.getPosX(DistanceUnit.METER), device.getPosY(DistanceUnit.METER),
                device.getHeading(AngleUnit.RADIANS));
    }

    String status() {
        return device == null ? "未接続" : String.valueOf(status);
    }

    private static EncoderDirection direction(boolean reversed) {
        return reversed ? EncoderDirection.REVERSED : EncoderDirection.FORWARD;
    }
}
