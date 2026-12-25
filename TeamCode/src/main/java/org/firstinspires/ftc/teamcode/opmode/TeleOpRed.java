package org.firstinspires.ftc.teamcode.opmode;

import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.robot.Alliance;

/** 赤の手動操縦。中身は HokageTeleOp。 */
@TeleOp(name = "Hokage TeleOp RED", group = "HOKAGE")
public final class TeleOpRed extends HokageTeleOp {
    public TeleOpRed() {
        super(Alliance.RED);
    }
}
