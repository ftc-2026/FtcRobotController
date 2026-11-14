package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

/**
 * Software task 21 - fallback auto.
 * G305 requires an autonomous OpMode to be selected and INIT'd every match,
 * even if you don't want to move. Select this one when anything is wrong.
 */
@Autonomous(name = "Do Nothing", group = "Botrageous", preselectTeleOp = "Botrageous TeleOp")
public class AutoDoNothing extends LinearOpMode {
    @Override
    public void runOpMode() {
        telemetry.addLine("Do-nothing auto. Robot will not move.");
        telemetry.update();
        waitForStart();
    }
}
