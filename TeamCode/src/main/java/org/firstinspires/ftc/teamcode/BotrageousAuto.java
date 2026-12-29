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
 * All the plans from the auto options doc, picked from a menu during INIT.
 *
 *   A          Front launch + Park
 *   B          Plan A after a 5 to 12 second delay
 *   C          Front launch + Leave
 *   D          Leave + Park
 *   E          Leave
 *   F          Do nothing
 *   G no wait  Rear launch + Park      (only if OUR raised CELL is at the parking end)
 *   H          Rear park, hold 4 POLLEN
 *
 * A, B, C, G and H start with the FRONT of the robot touching the wall.
 * D and E start with the BACK of the robot touching the wall.
 * The moves are the same for Red and Blue, so there is no alliance to pick.
 *
 * INIT menu, gamepad 1:
 *   dpad left/right = plan
 *   dpad up/down    = Plan B's delay, 5 to 12 s (does nothing in the other plans)
 */
@Autonomous(name = "Botrageous Auto", group = "Botrageous", preselectTeleOp = "Botrageous TeleOp")
public class BotrageousAuto extends LinearOpMode {

    // ======== 1. ROUTES: measure on your field, in inches ========
    // Plan B uses Plan A's numbers.
    // In A, B, C, G and H, backing up moves AWAY from the wall. In D and E, forward does. Left and right are the robot's own left and right.
    static final double A_BACK_OFF_WALL_IN = 4;
    static final double A_RIGHT_TO_LANE_IN = 29;
    static final double A_BACK_DOWN_LANE_IN = 85;
    static final double A_RIGHT_TO_PARK_IN = 15;

    static final double REAR_BACK_OFF_WALL_IN = 17;
    static final double REAR_LEFT_TO_PARK_IN = 45;

    static final double D_FORWARD_OFF_WALL_IN = 4;
    static final double D_LEFT_TO_PARK_IN = 24;

    static final double E_FORWARD_IN = 18;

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

    // ======== 5. PLAN B DELAY, in seconds ========
    static final int B_MIN_DELAY_SECONDS = 5;   // also the default
    static final int B_MAX_DELAY_SECONDS = 12;  // leaves time to finish parking

    enum Plan {
        A("A: Front launch + Park", "Red C1 / Blue D6", "FRONT on the wall"),
        B("B: Plan A after a delay", "Red C1 / Blue D6", "FRONT on the wall"),
        C("C: Front launch + Leave", "Red C1 / Blue D6", "FRONT on the wall"),
        D("D: Leave + Park", "Red A4 / Blue F3", "BACK on the wall"),
        E("E: Leave", "Any clear wall spot", "BACK on the wall"),
        F("F: Do nothing", "Any legal spot", "Robot will not move"),
        G_NO_WAIT("G no wait: Rear launch + Park", "Red C6 / Blue D1", "FRONT on the wall"),
        H("H: Rear park, hold 4 POLLEN", "Red C6 / Blue D1", "FRONT on the wall");

        final String label, startTile, placement;

        Plan(String label, String startTile, String placement) {
            this.label = label;
            this.startTile = startTile;
            this.placement = placement;
        }
    }

    private DcMotor fl, fr, bl, br;
    private DcMotor[] drive;
    private DcMotorEx launcher;
    private CRServo windmill;
    private IMU imu;
    private Plan plan = Plan.A;
    private int planBDelaySeconds = B_MIN_DELAY_SECONDS;
    private boolean offCourse = false;
    private final ElapsedTime autoTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        setUpHardware();
        runMenu();
        if (isStopRequested()) return;

        autoTimer.reset();
        imu.resetYaw();
        if (plan == Plan.B) sleep(planBDelaySeconds * 1000L);

        switch (plan) {
            case A:
            case B:   // same moves as A; only the delay above is different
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
            case D:
                forward(D_FORWARD_OFF_WALL_IN);
                left(D_LEFT_TO_PARK_IN);
                break;
            case E:
                forward(E_FORWARD_IN);
                break;
            case F:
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
            if (gamepad1.dpad_right && !rightWas) plan = plans[(plan.ordinal() + 1) % plans.length];
            if (gamepad1.dpad_left && !leftWas) plan = plans[(plan.ordinal() + plans.length - 1) % plans.length];
            if (plan == Plan.B) {
                if (gamepad1.dpad_up && !upWas) planBDelaySeconds = Math.min(planBDelaySeconds + 1, B_MAX_DELAY_SECONDS);
                if (gamepad1.dpad_down && !downWas) planBDelaySeconds = Math.max(planBDelaySeconds - 1, B_MIN_DELAY_SECONDS);
            }
            rightWas = gamepad1.dpad_right;
            leftWas = gamepad1.dpad_left;
            upWas = gamepad1.dpad_up;
            downWas = gamepad1.dpad_down;

            telemetry.addData("PLAN", plan.label);
            telemetry.addData("START TILE", plan.startTile);
            telemetry.addData("PLACEMENT", plan.placement);
            if (plan == Plan.B) telemetry.addData("DELAY", "%d s  (dpad up/down)", planBDelaySeconds);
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

    private void forward(double inches) { move(inches, false); }
    private void back(double inches)    { move(-inches, false); }
    private void right(double inches)   { move(inches, true); }
    private void left(double inches)    { move(-inches, true); }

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