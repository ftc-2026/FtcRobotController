package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Software task 15 - LEAVE (3 pts) + AUTO PARK in the LOADING ZONE (5 pts).
 * Drives forward off the wall, then strafes sideways into the LOADING ZONE.
 * Works the same for Red and Blue, so there is no team color to pick.
 * During INIT on gamepad 1: dpad up/down = start delay.
 */
@Autonomous(name = "Leave + Park", group = "Botrageous", preselectTeleOp = "Botrageous TeleOp")
public class AutoLeavePark extends LinearOpMode {

    static final String FRONT_LEFT  = "left_front_drive";
    static final String FRONT_RIGHT = "right_front_drive";
    static final String BACK_LEFT   = "left_back_drive";
    static final String BACK_RIGHT  = "right_back_drive";

    // Copy your tuned TICKS_PER_INCH line from AutoLeave if you changed it
    static final double TICKS_PER_REV     = 537.7;
    static final double WHEEL_DIAMETER_IN = 104.0 / 25.4;
    static final double TICKS_PER_INCH    = TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);
    static final double STRAFE_MULTIPLIER = 1.1;   // mecanum rollers slip sideways; tune

    // ---- Path to the LOADING ZONE: measure these on your field ----
    // Forward = away from the wall. Strafe: positive = robot's right, negative = left.
    static final double FORWARD_IN = 4.0;
    static final double STRAFE_IN  = -24.0;

    static final double DRIVE_POWER       = 0.4;
    static final double MAX_MOVE_SECONDS  = 5.0;
    static final int    MAX_DELAY_SECONDS = 20;

    private DcMotor fl, fr, bl, br;
    private DcMotor[] drive;

    @Override
    public void runOpMode() {
        fl = hardwareMap.get(DcMotor.class, FRONT_LEFT);
        fr = hardwareMap.get(DcMotor.class, FRONT_RIGHT);
        bl = hardwareMap.get(DcMotor.class, BACK_LEFT);
        br = hardwareMap.get(DcMotor.class, BACK_RIGHT);
        drive = new DcMotor[]{fl, fr, bl, br};

        // Same directions as BotrageousTeleOp
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        int delaySeconds = 0;
        boolean upWas = false, downWas = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_up && !upWas)     delaySeconds = Math.min(delaySeconds + 1, MAX_DELAY_SECONDS);
            if (gamepad1.dpad_down && !downWas) delaySeconds = Math.max(delaySeconds - 1, 0);
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;

            telemetry.addLine("LEAVE + PARK auto");
            telemetry.addData("Start tile", "Red A4 / Blue F3, BACK on the wall");
            telemetry.addData("Start delay", "%d s  (dpad up/down)", delaySeconds);
            telemetry.update();
        }
        if (isStopRequested()) return;

        sleep(delaySeconds * 1000L);

        drive(FORWARD_IN, 0);    // LEAVE
        drive(0, STRAFE_IN);     // into the LOADING ZONE

        telemetry.addLine("Auto complete");
        telemetry.update();
    }

    /** Move forward and/or sideways. Same sign convention as BotrageousTeleOp's mecanumDrive. */
    private void drive(double forwardIn, double strafeIn) {
        int f = (int) Math.round(forwardIn * TICKS_PER_INCH);
        int s = (int) Math.round(strafeIn * TICKS_PER_INCH * STRAFE_MULTIPLIER);

        fl.setTargetPosition(fl.getCurrentPosition() + f + s);
        fr.setTargetPosition(fr.getCurrentPosition() + f - s);
        bl.setTargetPosition(bl.getCurrentPosition() + f - s);
        br.setTargetPosition(br.getCurrentPosition() + f + s);

        for (DcMotor m : drive) m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        for (DcMotor m : drive) m.setPower(DRIVE_POWER);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()
                && timer.seconds() < MAX_MOVE_SECONDS
                && (fl.isBusy() || fr.isBusy() || bl.isBusy() || br.isBusy())) {
            telemetry.addData("FL / FR", "%d / %d", fl.getCurrentPosition(), fr.getCurrentPosition());
            telemetry.addData("BL / BR", "%d / %d", bl.getCurrentPosition(), br.getCurrentPosition());
            telemetry.update();
        }

        for (DcMotor m : drive) {
            m.setPower(0);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }
    }
}