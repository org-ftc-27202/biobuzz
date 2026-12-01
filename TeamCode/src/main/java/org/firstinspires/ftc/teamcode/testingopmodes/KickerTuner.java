package org.firstinspires.ftc.teamcode.testingopmodes;

import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.Range;

/*
 * Find the kicker's RETRACT and KICK positions (Transfer.RETRACT / Transfer.KICK).
 *
 *   left stick Y    fine adjust
 *   dpad up/down    coarse adjust (+/- 0.05)
 *   dpad left       jump to 0.5 (servo center)
 *   X               save current pos as RETRACT
 *   B               save current pos as KICK
 *   A               toggle between saved RETRACT and KICK to check them
 *   Y               fire one kick (KICK, wait, back to RETRACT) like Transfer.launch
 *
 * Copy the saved numbers from telemetry into Transfer.java.
 */
@TeleOp(name = "Kicker Tuning", group = "Robot")
public class KickerTuner extends LinearOpMode {
    private static final double FINE_STEP = 0.0005;
    private static final double COARSE_STEP = 0.05;
    private static final double KICK_HOLD_MS = 400;

    @Override
    public void runOpMode() {
        Servo kicker = hardwareMap.get(Servo.class, "kicker");

        telemetry.addData("Kicker", "Press START to continue...");
        telemetry.update();

        waitForStart();

        double servoPos = 0.0;
        double retractPos = 0.0;
        double kickPos = 0.5;
        boolean atKick = false;

        boolean prevUp = false, prevDown = false, prevLeft = false;
        boolean prevA = false, prevB = false, prevX = false, prevY = false;

        while (opModeIsActive()) {
            servoPos -= FINE_STEP * gamepad1.left_stick_y;

            if (gamepad1.dpad_up && !prevUp) servoPos += COARSE_STEP;
            if (gamepad1.dpad_down && !prevDown) servoPos -= COARSE_STEP;
            if (gamepad1.dpad_left && !prevLeft) servoPos = 0.5;

            if (gamepad1.x && !prevX) retractPos = servoPos;
            if (gamepad1.b && !prevB) kickPos = servoPos;

            if (gamepad1.a && !prevA) {
                atKick = !atKick;
                servoPos = atKick ? kickPos : retractPos;
            }

            if (gamepad1.y && !prevY) {
                kicker.setPosition(kickPos);
                sleep((long) KICK_HOLD_MS);
                servoPos = retractPos;
                atKick = false;
            }

            servoPos = Range.clip(servoPos, 0.0, 1.0);
            kicker.setPosition(servoPos);

            prevUp = gamepad1.dpad_up;
            prevDown = gamepad1.dpad_down;
            prevLeft = gamepad1.dpad_left;
            prevA = gamepad1.a;
            prevB = gamepad1.b;
            prevX = gamepad1.x;
            prevY = gamepad1.y;

            telemetry.addData("Pos", "%.4f", servoPos);
            telemetry.addData("RETRACT (X)", "%.4f", retractPos);
            telemetry.addData("KICK (B)", "%.4f", kickPos);
            telemetry.addLine("stick=fine  dpad=coarse  A=toggle  Y=fire");
            telemetry.update();
        }
    }
}
