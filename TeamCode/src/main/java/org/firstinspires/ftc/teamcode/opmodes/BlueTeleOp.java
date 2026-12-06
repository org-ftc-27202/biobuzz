package org.firstinspires.ftc.teamcode.opmodes;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Sator;

/** Blue alliance TeleOp. All the controls live in MainTeleOp. */
@NextTeleop(name = "Blue TeleOp", group = "TeleOp")
public class BlueTeleOp extends MainTeleOp {
    public BlueTeleOp(Sator robot) {
        super(robot, false);
    }
}
