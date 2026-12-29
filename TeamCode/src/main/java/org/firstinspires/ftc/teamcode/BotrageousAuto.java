package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * The launch plans from the auto options doc, picked from a menu during INIT.
 *
 *   A          Front launch + Park     (Plan B is Plan A with a start delay)
 *   C          Front launch + Leave
 *   G no wait  Rear launch + Park      (only if OUR raised CELL is at the parking end)
 *   H          Rear park, hold 4 POLLEN
 *
 * Every plan starts with the FRONT of the robot touching the wall and the launcher
 * facing the HIVE. The moves are the same for Red and Blue.
 *
 * INIT menu, gamepad 1:
 *   dpad left/right = plan    dpad up/down = start delay    Cross = Blue, Circle = Red
 *
 * Plans D, E and F stay in their own files as backups.
 */
@Autonomous(name = "Launch Plans", group = "Botrageous", preselectTeleOp = "Botrageous TeleOp")
public class BotrageousAuto extends LinearOpMode {

    // ======== 1. ROUTES: measure on your field, in inches ========
    // Backing up moves AWAY from the wall. Left and right are the robot's own left and right.
    static final double A_BACK_OFF_WALL_IN = 4;
    static final double A_RIGHT_TO_LANE_IN = 29;
    static final double A_BACK_DOWN_LANE_IN = 85;
    static final double A_RIGHT_TO_PARK_IN = 15;

    static final double REAR_BACK_OFF_WALL_IN = 17;
    static final double REAR_LEFT_TO_PARK_IN = 45;

    // ======== 2. LAUNCHER: keep the same as BotrageousTeleOp ========
    static final int LAUNCHER_TARGET_VELOCITY = 1350;
    static final int LAUNCHER_MIN_VELOCITY = 1290;
    static final PIDFCoefficients LAUNCHER_PIDF = new PIDFCoefficients(40, 0, 0, 12.5);
    static final double LAUNCH_SECONDS = 6.0;   // includes spin-up; shorten once you've timed it

    // ======== 3. IMU: leave USE_IMU false until the heading check passes ========
    static final boolean USE_IMU = false;
    static final RevHubOrientationOnRobot.LogoFacingDirection LOGO =
            RevHubOrientationOnRobot.LogoFacingDirection.UP;
    static final RevHubOrientationOnRobot.UsbFacingDirection USB =
            RevHubOrientationOnRobot.UsbFacingDirection.FORWARD;

    // ======== 4. DRIVING: same numbers as AutoLeavePark ========
    static final double TICKS_PER_REV = 537.7;
    static final double WHEEL_DIAMETER_IN = 104.0 / 25.4;
    static final double TICKS_PER_INCH = TICKS_PER_REV / (WHEEL_DIAMETER_IN * Math.PI);
    static final double STRAFE_MULTIPLIER = 1.1;
    static final double DRIVE_POWER = 0.4;
    static final double MIN_POWER = 0.12;
    static final double HEADING_GAIN = 0.02;    // turn power per degree off course
    static final double MAX_HEADING_ERROR = 20; // degrees; more than this = stop, something is wrong
    static final int MAX_DELAY_SECONDS = 8;

    enum Alliance { NOT_SET, BLUE, RED }

    enum Plan {
        A("A: Front launch + Park", "C1", "D6"),
        C("C: Front launch + Leave", "C1", "D6"),
        G_NO_WAIT("G no wait: Rear launch + Park", "C6", "D1"),
        H("H: Rear park, hold 4 POLLEN", "C6", "D1");

        final String label, redTile, blueTile;

        Plan(String label, String redTile, String blueTile) {
            this.label = label;
            this.redTile = redTile;
            this.blueTile = blueTile;
        }
    }

    private DcMotor fl, fr, bl, br;
    private DcMotor[] drive;
    private DcMotorEx launcher;
    private CRServo windmill;
    private IMU imu;
    private Plan plan = Plan.A;
    private Alliance alliance = Alliance.NOT_SET;
    private int delaySeconds = 0;
    private boolean offCourse = false;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        setUpHardware();
        runMenu();
        if (isStopRequested()) return;

        autoTimer.reset();
        imu.resetYaw();
        sleep(delaySeconds * 1000L);

        switch (plan) {
            case A:
                launch();
                back(A_BACK_OFF_WALL_IN);
                right(A_RIGHT_TO_LANE_IN);
                back(A_BACK_DOWN_LANE_IN);
                right(A_RIGHT_TO_PARK_IN);
                break;
            case C:
                launch();
                back(A_BACK_OFF_WALL_IN);
                break;
            case G_NO_WAIT:
                launch();
                back(REAR_BACK_OFF_WALL_IN);
                left(REAR_LEFT_TO_PARK_IN);
                break;
            case H:
                back(REAR_BACK_OFF_WALL_IN);
                left(REAR_LEFT_TO_PARK_IN);
                break;
        }

        telemetry.addData(offCourse ? "STOPPED: turned too far" : "Finished", "%.1f s", autoTimer.seconds());
        telemetry.addData("Final heading", "%.1f", heading());
        telemetry.update();
        while (opModeIsActive()) idle();   // keep the result on the screen
    }

    private void setUpHardware() {
        fl = hardwareMap.get(DcMotor.class, "left_front_drive");
        fr = hardwareMap.get(DcMotor.class, "right_front_drive");
        bl = hardwareMap.get(DcMotor.class, "left_back_drive");
        br = hardwareMap.get(DcMotor.class, "right_back_drive");
        drive = new DcMotor[]{fl, fr, bl, br};
        fl.setDirection(DcMotorSimple.Direction.REVERSE);
        bl.setDirection(DcMotorSimple.Direction.REVERSE);
        fr.setDirection(DcMotorSimple.Direction.FORWARD);
        br.setDirection(DcMotorSimple.Direction.FORWARD);
        for (DcMotor m : drive) {
            m.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
            m.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
            m.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        }

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, LAUNCHER_PIDF);
        windmill = hardwareMap.get(CRServo.class, "windmillServo");
        windmill.setDirection(DcMotorSimple.Direction.REVERSE);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(LOGO, USB)));
    }

    private void runMenu() {
        Plan[] plans = Plan.values();
        boolean upWas = false, downWas = false, leftWas = false, rightWas = false;
        while (opModeInInit()) {
            if (gamepad1.cross) alliance = Alliance.BLUE;
            if (gamepad1.circle) alliance = Alliance.RED;
            if (gamepad1.dpad_right && !rightWas) plan = plans[(plan.ordinal() + 1) % plans.length];
            if (gamepad1.dpad_left && !leftWas) plan = plans[(plan.ordinal() + plans.length - 1) % plans.length];
            if (gamepad1.dpad_up && !upWas) delaySeconds = Math.min(delaySeconds + 1, MAX_DELAY_SECONDS);
            if (gamepad1.dpad_down && !downWas) delaySeconds = Math.max(delaySeconds - 1, 0);
            rightWas = gamepad1.dpad_right;
            leftWas = gamepad1.dpad_left;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;

            String tile = alliance == Alliance.RED ? plan.redTile
                    : alliance == Alliance.BLUE ? plan.blueTile
                    : "Red " + plan.redTile + " / Blue " + plan.blueTile;
            telemetry.addData("PLAN", plan.label);
            telemetry.addData("ALLIANCE", alliance == Alliance.NOT_SET
                    ? "NOT SET (Cross = Blue, Circle = Red)" : alliance.toString());
            telemetry.addData("START TILE", tile + ", front on the wall");
            telemetry.addData("DELAY", "%d s", delaySeconds);
            if (plan == Plan.G_NO_WAIT) telemetry.addLine("ONLY if the CELL by the launcher is RAISED");
            telemetry.addData("Heading", "%.1f  (turn robot left: should go UP)", heading());
            telemetry.addData("IMU steering", USE_IMU ? "ON" : "off");
            telemetry.update();
        }
    }

    /** Same rule as TeleOp: feed only while the flywheel is fast enough. */
    private void launch() {
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        ElapsedTime timer = new ElapsedTime();
        while (opModeIsActive() && timer.seconds() < LAUNCH_SECONDS) {
            boolean ready = launcher.getVelocity() > LAUNCHER_MIN_VELOCITY;
            windmill.setPower(ready ? 1 : 0);
            telemetry.addData("Launching", "%.1f s", timer.seconds());
            telemetry.addData("Launcher speed", "%.0f", launcher.getVelocity());
            telemetry.addData("Feeding", ready);
            telemetry.update();
        }
        windmill.setPower(0);
        launcher.setVelocity(0);
    }

    private void back(double inches)  { move(-inches, false); }
    private void right(double inches) { move(inches, true); }
    private void left(double inches)  { move(-inches, true); }

    /** Drive one straight line. Forward and right are positive. */
    private void move(double inches, boolean strafing) {
        if (offCourse) return;
        int fl0 = fl.getCurrentPosition(), fr0 = fr.getCurrentPosition();
        int bl0 = bl.getCurrentPosition(), br0 = br.getCurrentPosition();
        double timeout = 1.5 + Math.abs(inches) / 12;   // safety stop if a wheel stalls
        ElapsedTime timer = new ElapsedTime();

        while (opModeIsActive() && timer.seconds() < timeout) {
            double a = fl.getCurrentPosition() - fl0, b = fr.getCurrentPosition() - fr0;
            double c = bl.getCurrentPosition() - bl0, d = br.getCurrentPosition() - br0;
            double done = strafing
                    ? (a - b - c + d) / 4 / TICKS_PER_INCH / STRAFE_MULTIPLIER
                    : (a + b + c + d) / 4 / TICKS_PER_INCH;
            double left = inches - done;
            if (Math.abs(left) < 0.5) break;

            // Speed up gently, slow down over the last 10 inches
            double power = Math.min(DRIVE_POWER, MIN_POWER + timer.seconds() * 0.8);
            power = Math.min(power, Math.max(MIN_POWER, Math.abs(left) * 0.04));
            power *= Math.signum(left);

            // Steer back to the starting direction. Heading + means turned left, so turn right.
            double turn = 0;
            if (USE_IMU) {
                double off = heading();
                if (Math.abs(off) > MAX_HEADING_ERROR) {
                    offCourse = true;
                    break;
                }
                turn = Math.max(-0.2, Math.min(0.2, off * HEADING_GAIN));
            }

            double f = strafing ? 0 : power, s = strafing ? power : 0;
            fl.setPower(f + s + turn);
            fr.setPower(f - s - turn);
            bl.setPower(f - s + turn);
            br.setPower(f + s - turn);

            telemetry.addData("Auto time", "%.1f s", autoTimer.seconds());
            telemetry.addData("Moved", "%.1f of %.1f in", done, inches);
            telemetry.addData("Heading", "%.1f", heading());
            telemetry.update();
        }
        for (DcMotor m : drive) m.setPower(0);
        sleep(100);
    }

    private double heading() {
        return imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.DEGREES);
    }
}
