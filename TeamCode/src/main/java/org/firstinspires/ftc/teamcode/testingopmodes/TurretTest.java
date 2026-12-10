package org.firstinspires.ftc.teamcode.testingopmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

@TeleOp(name = "Turret Motor Test", group = "Robot")

public class TurretTest extends LinearOpMode {
    DcMotorEx turret;

    @Override
    public void runOpMode() {
        turret = hardwareMap.get(DcMotorEx.class, "turretMotor");
        turret.setDirection(DcMotorSimple.Direction.REVERSE);

        telemetry.addData("Turret Motor", "Press START to continue...");
        telemetry.update();

        waitForStart();

        double turretTargetVelocity = 0.0;

        while (opModeIsActive()) {
            turretTargetVelocity -= 2 * gamepad1.left_stick_y;

            turret.setVelocity(turretTargetVelocity);

            telemetry.addData("Turret Motor", "TVelocity: " + turretTargetVelocity);
            telemetry.addData("Turret Motor", "AVelocity: " + turret.getVelocity());
            telemetry.update();
        }
    }
}