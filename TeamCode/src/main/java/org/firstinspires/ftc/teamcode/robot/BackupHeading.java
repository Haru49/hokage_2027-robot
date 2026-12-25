package org.firstinspires.ftc.teamcode.robot;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.IMU;
import java.util.List;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Pinpointが途切れた時の、向きの予備。Control Hubの中のIMUを使う。分かるのは向きだけで、場所は分からない。
 *
 * <p>Pinpointが正常な間に「Pinpointの向き − IMUの向き」を覚えておき、途切れたら IMUの向き + その差 を使う。
 */
final class BackupHeading {
    // 読むのに数ミリ秒かかるので、正常な間は時々だけ読む。
    private static final long LEARN_EVERY = 250 * RobotConstants.MS;
    // 回っている間は、2つを読む時刻のずれが向きの差に見えてしまう。
    private static final double SLOW = Math.toRadians(20);
    private static final double MOST_DISAGREEMENT = Math.toRadians(15);

    private final IMU imu;
    private boolean learned, agrees = true;
    private double difference;
    private long learnedAt;

    BackupHeading(HardwareMap map, List<String> missing) {
        IMU found = map.tryGet(IMU.class, RobotConstants.HubImu.DEVICE);
        try {
            if (found != null && !found.initialize(new IMU.Parameters(
                    new RevHubOrientationOnRobot(RobotConstants.HubImu.LOGO, RobotConstants.HubImu.USB)))) found = null;
        } catch (IllegalArgumentException impossibleOrientation) {
            found = null; // ロゴとUSBの向きの組がありえない。予備なので、OpModeは止めない
        }
        imu = found;
        if (imu == null) missing.add(RobotConstants.HubImu.DEVICE + "（向きの予備）");
    }

    /** Pinpointが届いた周に呼ぶ。 */
    void learn(long now, double pinpointHeading, double turnRate) {
        if (imu == null || learned && now - learnedAt < LEARN_EVERY || Math.abs(turnRate) > SLOW) return;
        double raw = raw();
        if (!Double.isFinite(raw)) return;
        double seen = Math.IEEEremainder(pinpointHeading - raw, 2 * Math.PI);
        // 機体を回した後に差が大きく変わったら、Hubの取り付けの向きの設定か、どちらかのジャイロが違っている。
        if (learned) agrees = Math.abs(Math.IEEEremainder(seen - difference, 2 * Math.PI)) <= MOST_DISAGREEMENT;
        if (!agrees) return;
        difference = seen;
        learned = true;
        learnedAt = now;
    }

    /** Pinpointが0から数え直した時。INIT中のジャイロの初期化でも起きるので、STARTの時にも呼ぶ。 */
    void forget() {
        learned = false;
        agrees = true;
    }

    /** Pinpointの向きに合わせた値[rad]。使えなければ NaN。 */
    double read() {
        return imu == null || !learned || !agrees ? Double.NaN : raw() + difference;
    }

    /** 機体を回した時、IMUがPinpointと同じだけ回ったか。 */
    boolean agrees() {
        return agrees;
    }

    private double raw() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
    }
}
