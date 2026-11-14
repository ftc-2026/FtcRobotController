package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Software task 14 - LEAVE (3 pts).
 * Drives straight off the perimeter wall using the drive-motor encoders.
 * No odometry or IMU needed. During INIT, gamepad 1 dpad up/down sets a
 * start delay so you can wait for your alliance partner to clear the way.
 */
@Autonomous(name = "Leave", group = "Botrageous", preselectTeleOp = "Botrageous TeleOp")
public class AutoLeave extends LinearOpMode {

    // ---- 1. Must match the names in your Driver Hub robot configuration ----
    static final String FRONT_LEFT  = "left_front_drive";
    static final String FRONT_RIGHT = "right_front_drive";
    static final String BACK_LEFT   = "left_back_drive";
    static final String BACK_RIGHT  = "right_back_drive";

    // ---- 2. Strafer drivetrain: 312 RPM Yellow Jacket (537.7 ticks/rev),
    //         1:1 miter gears, 104 mm mecanum wheels ----
    static final double TICKS_PER_REV     = 537.7;
    static final double WHEEL_DIAMETER_IN = 104.0 / 25.4;
    static final double TICKS_PER_INCH    = TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI); // ~41.8

    // ---- 3. Tune these on the field ----
    static final double LEAVE_DISTANCE_IN = 18.0;  // negative = drive backwards
    static final double DRIVE_POWER       = 0.4;   // slow is accurate
    static final double MAX_DRIVE_SECONDS = 5.0;   // safety stop if a wheel stalls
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

        // ---- 4. Copy these four lines EXACTLY from your working TeleOp ----
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);

        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        // Start-delay picker during INIT
        int delaySeconds = 0;
        boolean upWas = false, downWas = false;
        while (opModeInInit()) {
            if (gamepad1.dpad_up && !upWas)     delaySeconds = Math.min(delaySeconds + 1, MAX_DELAY_SECONDS);
            if (gamepad1.dpad_down && !downWas) delaySeconds = Math.max(delaySeconds - 1, 0);
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;

            telemetry.addLine("LEAVE auto - ready");
            telemetry.addData("Start delay", "%d s  (gamepad 1 dpad up/down)", delaySeconds);
            telemetry.addData("Distance", "%.1f in", LEAVE_DISTANCE_IN);
            telemetry.update();
        }
        if (isStopRequested()) return;

        sleep(delaySeconds * 1000L);
        driveInches(LEAVE_DISTANCE_IN);

        telemetry.addLine("LEAVE complete");
        telemetry.update();
    }

    /** Drive straight forward (positive) or backward (negative) a set distance. */
    private void driveInches(double inches) {
        int move = (int) Math.round(inches * TICKS_PER_INCH);

        for (DcMotor m : drive) {
            m.setTargetPosition(m.getCurrentPosition() + move);
            m.setMode(DcMotor.RunMode.RUN_TO_POSITION);
        }
        for (DcMotor m : drive) m.setPower(DRIVE_POWER);

        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive()
                && timer.seconds() < MAX_DRIVE_SECONDS
                && (fl.isBusy() || fr.isBusy() || bl.isBusy() || br.isBusy())) {
            telemetry.addData("Target ticks", move);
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