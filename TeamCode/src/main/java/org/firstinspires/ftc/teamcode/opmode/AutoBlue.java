package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;

/** 青の自動操縦「強い場所」。角の4個、奥のFLOWER、横のFLOWERを全部取る。 */
@Autonomous(name = "Hokage Auto BLUE 1 強い場所", group = "HOKAGE", preselectTeleOp = "Hokage TeleOp BLUE")
public final class AutoBlue extends HokageAuto {
    public AutoBlue() {
        super(Alliance.BLUE, AutoPlan.STRONG);
    }
}
