package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "TellyOp", group = "Teleop")
public class TellyOp extends OpMode {

    // Shooter (flywheel)
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double SHOOTER_SPINUP_RPM = 4000;
    static final double SHOOTER_RPM = 410;
    static final double SHOOTER_SETTLE_SECONDS = 2.0;
    static final double SHOOTER_REVERSE_RPM = 250;
    static final double SHOOTER_RPM_TOLERANCE = 150;
    static final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(0.0, 0.0, 0.0, 0.0);

    // Intake and transfer
    static final double INTAKE_TICKS_PER_REV = 300;
    static final double INTAKE_RPM = 1100;
    static final double TRANSFER_POWER = 1.0;

    private Follower follower;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;
    private DcMotorEx shooterMotor;

    private final ElapsedTime sinceSpunUp = new ElapsedTime();
    private boolean spunUp = false;       // reached 4000
    private boolean readyToShoot = false; // 2 seconds after reaching 4000

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        intakeMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        shooterMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        // All zeros = not tuned yet, so keep the motor's default velocity PIDF instead.
        boolean pidfTuned = SHOOTER_PIDF.p != 0 || SHOOTER_PIDF.i != 0
                || SHOOTER_PIDF.d != 0 || SHOOTER_PIDF.f != 0;
        if (pidfTuned) {
            shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
    }

    @Override
    public void loop() {
        // ---------- Drive (gamepad 1) ----------
        // Face the robot away from you and press OPTIONS to re-zero field-centric heading.
        if (gamepad1.options) {
            Pose p = follower.pose();
            follower.setPose(new Pose(p.x(), p.y(), 0));
        }

        follower.manual(ManualDrive.fieldCentric(
                -gamepad1.left_stick_y,
                -gamepad1.left_stick_x,
                gamepad1.right_stick_x,
                follower.pose().heading()));
        follower.update();

        // ---------- Mechanisms (gamepad 2) ----------
        // Shooter: hold right trigger.
        boolean shooting = gamepad2.right_trigger_pressed;
        double measuredRpm = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;

        // Spin up to 4000, then drop to 1000. "Ready to shoot" is only a readout; it does not lock B.
        // Releasing the trigger starts over.
        if (!shooting) {
            spunUp = false;
            readyToShoot = false;
        } else if (!spunUp && measuredRpm >= SHOOTER_SPINUP_RPM - SHOOTER_RPM_TOLERANCE) {
            spunUp = true;
            sinceSpunUp.reset();
        }
        // Ready only once 2 seconds have passed AND the wheel is really down to 1000.
        // Stays true after that, so the RPM dip from a shot doesn't lock the feed.
        if (spunUp && sinceSpunUp.seconds() >= SHOOTER_SETTLE_SECONDS
                && measuredRpm <= SHOOTER_RPM + SHOOTER_RPM_TOLERANCE) {
            readyToShoot = true;
        }

        // Forward while shooting; reverse during intake/outtake, or with RB
        double shooterRpm = 0;
        if (shooting) {
            shooterRpm = spunUp ? SHOOTER_RPM : SHOOTER_SPINUP_RPM;
        } else if (gamepad2.left_trigger_pressed || gamepad2.left_bumper
                || gamepad2.right_bumper) {
            shooterRpm = -SHOOTER_REVERSE_RPM;
        }
        shooterMotor.setVelocity(rpmToTicksPerSec(shooterRpm, SHOOTER_TICKS_PER_REV));

        // Intake and transfer
        double intakeRpm = 0;
        double transferPower = 0;
        if (shooting) {
            // While shooting, both run only while B (feed) or X (back out) is held
            if (gamepad2.b) {
                intakeRpm = INTAKE_RPM;
                transferPower = TRANSFER_POWER;
            } else if (gamepad2.x) {
                intakeRpm = -INTAKE_RPM;
                transferPower = -TRANSFER_POWER;
            }
        } else if (gamepad2.left_bumper) {
            intakeRpm = INTAKE_RPM;
            transferPower = TRANSFER_POWER;
        } else if (gamepad2.left_trigger_pressed) {
            intakeRpm = -INTAKE_RPM;
            transferPower = -TRANSFER_POWER;
        } else if (gamepad2.b) {
            intakeRpm = INTAKE_RPM;
            transferPower = TRANSFER_POWER;
        } else if (gamepad2.x) {
            intakeRpm = -INTAKE_RPM;
            transferPower = -TRANSFER_POWER;
        }
        intakeMotor.setVelocity(rpmToTicksPerSec(intakeRpm, INTAKE_TICKS_PER_REV));
        transferMotor.setPower(transferPower);

        telemetry.addData("Shooter RPM", "%.0f / %.0f",
                measuredRpm, shooterRpm);
        telemetry.addData("Ready to shoot", readyToShoot ? "YES" : "no");
        telemetry.addData("Transfer power", "%.1f", transferPower);
        telemetry.update();
    }
}