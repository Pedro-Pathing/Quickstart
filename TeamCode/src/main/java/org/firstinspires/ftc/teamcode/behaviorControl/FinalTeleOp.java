package org.firstinspires.ftc.teamcode.behaviorControl;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

/*
 * Hardware: 4 mecanum drive motors, 1 intake motor, 1 launcher motor,
 *           1 continuous rotation servo (second intake, paddle shaft).
 *
 * Controls (gamepad1):
 *   Left stick          - drive forward/back and strafe
 *   Right stick X       - rotate
 *   Left trigger        - intake motor in
 *   Left bumper         - intake motor out (takes priority)
 *   Right trigger       - intake2 servo in
 *   B button            - intake2 servo out (takes priority)
 *   Launcher            - runs all the time after Play is pressed
 */
@TeleOp
public class FinalTeleOp extends OpMode {

    private DcMotor leftFrontDrive;
    private DcMotor leftBackDrive;
    private DcMotor rightFrontDrive;
    private DcMotor rightBackDrive;
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo intake2;

    // Must match the servo name in the Driver Station configuration exactly.
    private static final String INTAKE_SERVO_NAME = "intake2";

    // Encoder ticks per second. 1120 is about 2400 RPM on a 28 tick/rev motor.
    private static final int LAUNCHER_TARGET_VELOCITY = 1120;

    // Trigger and stick values smaller than these are ignored.
    private static final double TRIGGER_THRESHOLD = 0.1;
    private static final double STICK_DEADBAND = 0.08;

    private double leftFrontPower;
    private double rightFrontPower;
    private double leftBackPower;
    private double rightBackPower;
    private double intakePower;
    private double intake2Power;

    @Override
    public void init() {
        leftFrontDrive = hardwareMap.get(DcMotor.class, "left_front_drive");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "right_front_drive");
        leftBackDrive = hardwareMap.get(DcMotor.class, "left_back_drive");
        rightBackDrive = hardwareMap.get(DcMotor.class, "right_back_drive");
        intake = hardwareMap.get(DcMotor.class, "intake");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        intake2 = hardwareMap.get(CRServo.class, INTAKE_SERVO_NAME);

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        // Flip these if a part spins the wrong way.
        intake.setDirection(DcMotor.Direction.FORWARD);
        intake2.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);

        // Closed-loop velocity control for the launcher.
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        intake2.setPower(0);

        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void loop() {
        // Forward stick is negative, so invert it.
        mecanumDrive(
                -deadband(gamepad1.left_stick_y),
                deadband(gamepad1.left_stick_x),
                deadband(gamepad1.right_stick_x));

        runIntakes();
        runLauncher();

        telemetry.addData("Drive", "LF (%.2f) RF (%.2f) LB (%.2f) RB (%.2f)",
                leftFrontPower, rightFrontPower, leftBackPower, rightBackPower);
        telemetry.addData("Intake power", "%.2f", intakePower);
        telemetry.addData("Intake2 power", "%.2f", intake2Power);
        telemetry.addData("Launcher velocity", "%.0f (target %d)",
                launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
    }

    @Override
    public void stop() {
        leftFrontDrive.setPower(0);
        rightFrontDrive.setPower(0);
        leftBackDrive.setPower(0);
        rightBackDrive.setPower(0);
        intake.setPower(0);
        intake2.setPower(0);
        launcher.setVelocity(0);
    }

    private double deadband(double value) {
        return Math.abs(value) < STICK_DEADBAND ? 0 : value;
    }

    // Each intake has its own in and out buttons.
    private void runIntakes() {
        // Intake motor: left trigger = in, left bumper = out.
        if (gamepad1.left_bumper) {
            intakePower = -1;
        } else if (gamepad1.left_trigger > TRIGGER_THRESHOLD) {
            intakePower = 1;
        } else {
            intakePower = 0;
        }
        intake.setPower(intakePower);

        // intake2 servo: right trigger = in, B = out.
        if (gamepad1.b) {
            intake2Power = -1;
        } else if (gamepad1.right_trigger > TRIGGER_THRESHOLD) {
            intake2Power = 1;
        } else {
            intake2Power = 0;
        }
        intake2.setPower(intake2Power);
    }

    // Launcher runs all the time. 1120 is a velocity (ticks per second), not a power.
    private void runLauncher() {
        launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
    }

    private void mecanumDrive(double forward, double strafe, double rotate) {
        leftFrontPower = forward + strafe + rotate;
        rightFrontPower = forward - strafe - rotate;
        leftBackPower = forward - strafe + rotate;
        rightBackPower = forward + strafe - rotate;

        double max = Math.max(Math.abs(leftFrontPower), Math.abs(rightFrontPower));
        max = Math.max(max, Math.abs(leftBackPower));
        max = Math.max(max, Math.abs(rightBackPower));

        if (max > 1.0) {
            leftFrontPower /= max;
            rightFrontPower /= max;
            leftBackPower /= max;
            rightBackPower /= max;
        }

        leftFrontDrive.setPower(leftFrontPower);
        rightFrontDrive.setPower(rightFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightBackDrive.setPower(rightBackPower);
    }
}