package org.firstinspires.ftc.teamcode.hardware;

/** 回転数（RPM）で制御するモーター1個の窓口。実機用とPCテスト用を差し替える。 */
public interface RpmMotor {
    void setTargetRpm(double targetRpm);

    double getMeasuredRpm();

    /** 出力ゼロを指令する。 */
    void stop();
}
