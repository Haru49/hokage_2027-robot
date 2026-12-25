package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;

/** 赤の自動操縦「選んで変える」。何を取るか、最初に何秒待つかを、STARTの前に十字キーで選ぶ。 */
@Autonomous(name = "Hokage Auto RED 3 選んで変える", group = "HOKAGE", preselectTeleOp = "Hokage TeleOp RED")
public final class AutoRedCustom extends HokageAuto {
    public AutoRedCustom() {
        super(Alliance.RED, AutoPlan.CUSTOM);
    }
}
