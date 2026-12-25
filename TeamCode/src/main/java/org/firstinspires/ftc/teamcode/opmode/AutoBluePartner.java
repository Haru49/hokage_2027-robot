package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import org.firstinspires.ftc.teamcode.robot.Alliance;
import org.firstinspires.ftc.teamcode.robot.AutoPlan;

/** 青の自動操縦「味方と被りにくい」。最初に撃った後は、手前と角を味方に空け、横と奥のFLOWERだけを使う。 */
@Autonomous(name = "Hokage Auto BLUE 2 味方と被りにくい", group = "HOKAGE", preselectTeleOp = "Hokage TeleOp BLUE")
public final class AutoBluePartner extends HokageAuto {
    public AutoBluePartner() {
        super(Alliance.BLUE, AutoPlan.PARTNER);
    }
}
