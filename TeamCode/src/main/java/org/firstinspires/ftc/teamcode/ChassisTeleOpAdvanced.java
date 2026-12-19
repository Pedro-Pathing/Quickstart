package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.util.Range;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.YawPitchRollAngles;

/**
 * Advanced mecanum TeleOp
 *
 * Gamepad 1:
 *   Left stick     - drive (forward/strafe)
 *   Right stick X  - rotate
 *   Left bumper    - slow mode (hold)
 *   Options        - reset IMU heading (field "forward")
 *   Y              - toggle field-centric ON/OFF
 *
 * Tips:
 *   1. Verify motor names match your robot config.
 *   2. If strafe is reversed, flip the sign of x (see DRIVE_X_SIGN).
 *   3. If field-centric is rotated 90/180, fix Hub orientation below.
 */
@TeleOp(name = "Chassis Advanced")
public class ChassisTeleOpAdvanced extends LinearOpMode {

    // ---------- TUNING CONSTANTS ----------
    // Change these first when something feels wrong.
    private static final double DEADZONE = 0.08;          // ignore tiny stick noise
    private static final double SLOW_MODE_MULT = 0.35;    // hold LB for precision
    private static final double HEADING_KP = 0.025;       // heading-hold strength (deg -> power)
    private static final double ROTATE_DEADZONE = 0.08;   // below this, try to hold heading
    private static final double DRIVE_X_SIGN = 1.0;       // set to -1.0 if strafe is backwards

    // Your current mapping (double-check on the robot):
    //   LF -> frontLeft, RF -> backLeft, RB -> frontRight, LB -> backRight
    private DcMotor frontLeft, backLeft, frontRight, backRight;
    private IMU imu;

    private boolean fieldCentric = true;
    private boolean yWasPressed = false;   // for rising-edge toggle
    private double targetHeadingDeg = 0;   // heading we try to hold when not rotating

    @Override
    public void runOpMode() throws InterruptedException {
        setupHardware();

        telemetry.addLine("Initialized.");
        telemetry.addLine("Y = toggle field-centric");
        telemetry.addLine("Options = reset heading");
        telemetry.addLine("LB = slow mode");
        telemetry.update();

        waitForStart();
        imu.resetYaw();
        targetHeadingDeg = getHeadingDeg();

        while (opModeIsActive()) {
            handleToggles();

            // Raw sticks. FTC Y axis is inverted, so we flip it.
            double y  = -gamepad1.left_stick_y;
            double x  =  gamepad1.left_stick_x * DRIVE_X_SIGN;
            double rx =  gamepad1.right_stick_x;

            y  = applyDeadzone(y);
            x  = applyDeadzone(x);
            rx = applyDeadzone(rx);

            // Square the inputs (keep the sign).
            // This gives finer control near the center and full power at the edge.
            y  = squareKeepSign(y);
            x  = squareKeepSign(x);
            rx = squareKeepSign(rx);

            if (gamepad1.left_bumper) {
                y  *= SLOW_MODE_MULT;
                x  *= SLOW_MODE_MULT;
                rx *= SLOW_MODE_MULT;
            }

            double headingDeg = getHeadingDeg();
            double headingRad = Math.toRadians(headingDeg);

            double driveY = y;
            double driveX = x;

            // Field-centric: rotate the stick vector by -heading
            // so "up on the stick" always means the same field direction.
            if (fieldCentric) {
                driveX = x * Math.cos(-headingRad) - y * Math.sin(-headingRad);
                driveY = x * Math.sin(-headingRad) + y * Math.cos(-headingRad);
            }

            // Heading hold: if the driver is NOT commanding a turn,
            // add a small correction so the robot doesn't slowly spin.
            // If they ARE turning, remember the new heading as the target.
            double headingCorrection = 0;
            if (Math.abs(rx) < ROTATE_DEADZONE) {
                double error = angleWrapDeg(targetHeadingDeg - headingDeg);
                headingCorrection = Range.clip(error * HEADING_KP, -0.4, 0.4);
            } else {
                targetHeadingDeg = headingDeg;
            }

            double rotate = rx + headingCorrection;

            // Standard mecanum mix, then scale so no wheel exceeds 1.0
            double denom = Math.max(Math.abs(driveY) + Math.abs(driveX) + Math.abs(rotate), 1.0);

            double fl = (driveY + driveX + rotate) / denom;
            double bl = (driveY - driveX + rotate) / denom;
            double fr = (driveY - driveX - rotate) / denom;
            double br = (driveY + driveX - rotate) / denom;

            frontLeft.setPower(fl);
            backLeft.setPower(bl);
            frontRight.setPower(fr);
            backRight.setPower(br);

            telemetry.addData("Mode", fieldCentric ? "FIELD-CENTRIC" : "ROBOT-CENTRIC");
            telemetry.addData("Slow mode", gamepad1.left_bumper);
            telemetry.addData("Heading / Target", "%.1f / %.1f", headingDeg, targetHeadingDeg);
            telemetry.addData("Stick y x rx", "%.2f  %.2f  %.2f", y, x, rx);
            telemetry.addData("FL BL FR BR", "%.2f  %.2f  %.2f  %.2f", fl, bl, fr, br);
            telemetry.update();
        }
    }

    private void setupHardware() {
        frontLeft  = hardwareMap.dcMotor.get("LF");
        backLeft   = hardwareMap.dcMotor.get("RF"); // verify this name
        frontRight = hardwareMap.dcMotor.get("RB");
        backRight  = hardwareMap.dcMotor.get("LB");

        // If the robot drives backward when you push forward, swap REVERSE/FORWARD on both sides.
        frontLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        backLeft.setDirection(DcMotorSimple.Direction.REVERSE);
        frontRight.setDirection(DcMotorSimple.Direction.FORWARD);
        backRight.setDirection(DcMotorSimple.Direction.FORWARD);

        frontLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backLeft.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        frontRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        backRight.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        // Optional but useful: if motors have encoders, this makes speed more consistent.
        // Comment these 4 lines out if a motor has no encoder wired.
        frontLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backLeft.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        frontRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);
        backRight.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(
                new RevHubOrientationOnRobot(
                        RevHubOrientationOnRobot.LogoFacingDirection.UP,
                        RevHubOrientationOnRobot.UsbFacingDirection.BACKWARD
                )
        ));
    }

    private void handleToggles() {
        // Rising edge: toggle only once per button press, not every loop.
        if (gamepad1.y && !yWasPressed) {
            fieldCentric = !fieldCentric;
        }
        yWasPressed = gamepad1.y;

        if (gamepad1.options) {
            imu.resetYaw();
            targetHeadingDeg = 0;
        }
    }

    private double getHeadingDeg() {
        YawPitchRollAngles orient = imu.getRobotYawPitchRollAngles();
        return orient.getYaw(AngleUnit.DEGREES);
    }

    private static double applyDeadzone(double v) {
        return Math.abs(v) < DEADZONE ? 0.0 : v;
    }

    private static double squareKeepSign(double v) {
        return Math.signum(v) * v * v;
    }

    /** Wrap degrees to [-180, 180] so heading error takes the short way around. */
    private static double angleWrapDeg(double deg) {
        while (deg > 180)  deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }
}