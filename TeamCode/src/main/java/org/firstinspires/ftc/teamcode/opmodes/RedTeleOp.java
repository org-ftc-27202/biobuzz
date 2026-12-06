package org.firstinspires.ftc.teamcode.opmodes;

import dev.nextftc.robot.opmode.NextTeleop;
import org.firstinspires.ftc.teamcode.Sator;

/** Red alliance TeleOp. All the controls live in MainTeleOp. */
@NextTeleop(name = "Red TeleOp", group = "TeleOp")
public class RedTeleOp extends MainTeleOp {
    public RedTeleOp(Sator robot) {
        super(robot, true);
    }
}
