package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.robot.Alliance;

/** 青の手動操縦。中身は HokageTeleOp。 */
@TeleOp(name = "Hokage TeleOp BLUE", group = "HOKAGE")
public final class TeleOpBlue extends HokageTeleOp {
    public TeleOpBlue() {
        super(Alliance.BLUE);
    }
}
