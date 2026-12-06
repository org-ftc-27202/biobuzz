package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.Sator;

import dev.nextftc.robot.opmode.NextTeleop;

/** Blue alliance TeleOp. All the controls live in FarTeleOp. */
@NextTeleop(name = "Blue Far TeleOp", group = "TeleOp")
public class BlueFarTeleOp extends FarTeleOp {
    public BlueFarTeleOp(Sator robot) {
        super(robot, false);
    }
}
