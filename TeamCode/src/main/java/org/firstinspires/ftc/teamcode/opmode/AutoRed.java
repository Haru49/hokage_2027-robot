package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;

/** 赤の自動操縦「強い場所」。角の4個、奥のFLOWER、横のFLOWERを全部取る。 */
@Autonomous(name = "Hokage Auto RED 1 強い場所", group = "HOKAGE", preselectTeleOp = "Hokage TeleOp RED")
public final class AutoRed extends HokageAuto {
    public AutoRed() {
        super(Alliance.RED, AutoPlan.STRONG);
    }
}
