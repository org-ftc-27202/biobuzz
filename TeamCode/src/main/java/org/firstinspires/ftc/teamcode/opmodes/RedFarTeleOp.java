package org.firstinspires.ftc.teamcode.opmodes;

import org.firstinspires.ftc.teamcode.Sator;

import dev.nextftc.robot.opmode.NextTeleop;

/** Red alliance TeleOp. All the controls live in FarTeleOp. */
@NextTeleop(name = "Red Far TeleOp", group = "TeleOp")
public class RedFarTeleOp extends FarTeleOp {
    public RedFarTeleOp(Sator robot) {
        super(robot, true);
    }
}
