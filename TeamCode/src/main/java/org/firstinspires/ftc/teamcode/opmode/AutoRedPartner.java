package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;

/** 赤の自動操縦「味方と被りにくい」。最初に撃った後は、手前と角を味方に空け、横と奥のFLOWERだけを使う。 */
@Autonomous(name = "Hokage Auto RED 2 味方と被りにくい", group = "HOKAGE", preselectTeleOp = "Hokage TeleOp RED")
public final class AutoRedPartner extends HokageAuto {
    public AutoRedPartner() {
        super(Alliance.RED, AutoPlan.PARTNER);
    }
}
