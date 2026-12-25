package org.firstinspires.ftc.teamcode.hardware;

import org.firstinspires.ftc.teamcode.calc.MecanumMotorRpms;

/** 足回り4輪へ出力を指令する窓口。実機用とPCテスト用を差し替える。 */
public interface DriveMotors {
    void setMotorRpms(MecanumMotorRpms motorRpms);
}
