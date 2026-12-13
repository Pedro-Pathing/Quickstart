
package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Config
@TeleOp(name = "teleeop2", group = "Teleop")
public class Teleop_better_shooter extends OpMode {

    // ---------- SHOOTER SETTINGS ----------

    public static double SHOOTER_RPM = 3700;
    public static double SHOOTER_TICKS_PER_REV = 28.0;

    // BioBuzzBot's existing starting PIDF values
    public static double SHOOTER_P = 25.0;
    public static double SHOOTER_I = 0.0;
    public static double SHOOTER_D = 0.0;
    public static double SHOOTER_F = 12.5;

    public static double SHOOTER_RPM_TOLERANCE = 150;
    public static double SHOOTER_REVERSE_RPM = 1500;

    public static double TRANSFER_POWER = 1.0;

    // ---------- INTAKE SETTINGS ----------

    public static double INTAKE_TICKS_PER_REV = 300;
    public static double INTAKE_RPM = 1100;

    // ---------- FLOWER SERVO ----------

    public static double FLOWER_UP_ANGLE = 0;
    public static double FLOWER_DOWN_ANGLE = 83;

    // ---------- HARDWARE ----------

    private Follower follower;

    private DcMotorEx shooterMotor;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;

    private Servo flowerServo;

    private boolean lastY = false;
    private boolean flowerDown = false;

    // ---------- HELPER METHODS ----------

    private double rpmToTicks(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    // ---------- REFERENCE-TEAM PIDF LOOP ----------

    private void shooterPIDFLoop(double targetRPM) {

        // Apply PIDF coefficients EVERY loop,
        // following the reference team's Shooter.java.

        shooterMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(
                        SHOOTER_P,
                        SHOOTER_I,
                        SHOOTER_D,
                        SHOOTER_F
                )
        );

        // Continuously command the same target velocity.
        shooterMotor.setVelocity(
                rpmToTicks(targetRPM, SHOOTER_TICKS_PER_REV)
        );
    }

    // ---------- INIT ----------

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(
                DcMotorEx.class, "shooterMotor"
        );

        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intakeMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotor.class, "transferMotor"
        );

        flowerServo = hardwareMap.get(
                Servo.class, "flowerMotor"
        );

        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setDirection(
                DcMotorSimple.Direction.REVERSE
        );

        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        flowerServo.setPosition(FLOWER_UP_ANGLE / 180.0);
    }

    @Override
    public void start() {

        follower.setPose(new Pose(0, 0, 0));
        follower.update();

        flowerServo.setPosition(FLOWER_UP_ANGLE / 180.0);
    }

    // ---------- MAIN LOOP ----------

    @Override
    public void loop() {

        // ---------- DRIVE ----------

        if (gamepad1.options) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), 0));
        }

        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                -gamepad1.right_stick_x,
                follower.pose().heading()
        ));

        follower.update();

        // ---------- SHOOTER ----------

        boolean shooterRequested = gamepad2.right_trigger > 0.1;

        double targetRPM = 0;

        if (shooterRequested) {
            targetRPM = SHOOTER_RPM;
        } else if (gamepad2.right_bumper) {
            targetRPM = -SHOOTER_REVERSE_RPM;
        }

        // This rewrites PIDF and commands velocity every loop.
        shooterPIDFLoop(targetRPM);

        double measuredRPM =
                shooterMotor.getVelocity()
                        * 60.0 / SHOOTER_TICKS_PER_REV;

        boolean atSpeed =
                shooterRequested &&
                        Math.abs(measuredRPM - SHOOTER_RPM)
                                <= SHOOTER_RPM_TOLERANCE;

        // ---------- TRANSFER ----------

        double transferPower = 0;

        // B / X run the transfer immediately, regardless of shooter RPM.
        if (gamepad2.b) {
            transferPower = -TRANSFER_POWER;   // feed
        } else if (gamepad2.x) {
            transferPower = TRANSFER_POWER;    // reverse
        }

        transferMotor.setPower(transferPower);

        // ---------- INTAKE ----------

        double intakeRPM = 0;

        if (gamepad2.left_trigger > 0.1) {
            intakeRPM = -INTAKE_RPM;
        } else if (gamepad2.left_bumper) {
            intakeRPM = INTAKE_RPM;
        }

        intakeMotor.setVelocity(
                rpmToTicks(intakeRPM, INTAKE_TICKS_PER_REV)
        );

        // ---------- FLOWER SERVO ----------

        if (gamepad2.y && !lastY) {
            flowerDown = !flowerDown;
        }

        lastY = gamepad2.y;

        double flowerAngle = flowerDown
                ? FLOWER_DOWN_ANGLE
                : FLOWER_UP_ANGLE;

        flowerServo.setPosition(flowerAngle / 180.0);

        // ---------- TELEMETRY ----------

        telemetry.addData("Target RPM", targetRPM);
        telemetry.addData("Actual RPM", "%.0f", measuredRPM);

        telemetry.addData("Shooter ready", atSpeed);

        telemetry.addData("Transfer power", transferPower);

        telemetry.addData("Flower", flowerDown ? "DOWN" : "UP");

        telemetry.update();
    }

    @Override
    public void stop() {

        shooterMotor.setVelocity(0);
        intakeMotor.setPower(0);
        transferMotor.setPower(0);
    }
}
