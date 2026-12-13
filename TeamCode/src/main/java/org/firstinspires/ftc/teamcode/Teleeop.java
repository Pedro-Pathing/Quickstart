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
import com.qualcomm.robotcore.util.ElapsedTime;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Driver TeleOp with the straight motor mapping ("shooterMotor" = shooter,
 * "intakeMotor" = intake). The FlowerPath autos read their shooter/intake constants from here.
 *
 * Gamepad 1: left stick = drive, right stick X = turn, OPTIONS = re-zero field-centric heading.
 * Gamepad 2:
 *   RT (hold)   shooter at SHOOTER_RPM. While held: B = feed, X = back out.
 *               Holding B slowly raises the speed so later balls don't fall short.
 *   LB          intake + transfer in (shooter slowly backwards)
 *   LT          intake + transfer out (shooter slowly backwards)
 *   B / X       intake + transfer forward / reverse
 *   RB          shooter slowly backwards
 *   Y (press)   toggle flower servo up/down
 *
 * SHOOTER_RPM, BOOST_PER_SECOND and MAX_BOOST are live-editable in FTC Dashboard.
 * Dashboard edits last until the robot app restarts; change the default here to keep it.
 */
@Config
@TeleOp(name = "teleeop", group = "Teleop")
public class Teleeop extends OpMode {

    // Shooter (flywheel)
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    // Not final so FTC Dashboard can change it. The FlowerPath autos read it too.
    public static double SHOOTER_RPM = 3600;
    public static double BOOST_PER_SECOND = 435
            ; // RPM added per second of feeding
    public static double MAX_BOOST = 600;        // most it can add
    static final double SHOOTER_REVERSE_RPM = 500;
    static final double SHOOTER_RPM_TOLERANCE = 150;
    static final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(23.000, 0.000, 0.000, 11.222);

    // Intake and transfer
    static final double INTAKE_TICKS_PER_REV = 300;
    static final double INTAKE_RPM = 1100;
    static final double TRANSFER_POWER = 1.0;

    // Flower servo (position = angle / 180)
    static final double FLOWER_UP_ANGLE = 0;
    static final double FLOWER_DOWN_ANGLE = 83;

    private Follower follower;
    private DcMotorEx shooterMotor;
    private DcMotorEx intakeMotor;
    private DcMotor transferMotor;
    private Servo flowerServo;

    private final ElapsedTime loopTimer = new ElapsedTime();
    private double boost = 0;
    private boolean flowerDown = false;
    private boolean lastY = false;

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    static boolean pidfTuned() {
        return SHOOTER_PIDF.p != 0 || SHOOTER_PIDF.i != 0
                || SHOOTER_PIDF.d != 0 || SHOOTER_PIDF.f != 0;
    }

    @Override
    public void init() {
        // Telemetry goes to both the Driver Station and FTC Dashboard
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        flowerServo = hardwareMap.get(Servo.class, "flowerMotor");

        // Same directions as the FlowerPath autos
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        //shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        if (pidfTuned()) {
            shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void start() {
        follower.setPose(new Pose(0, 0, 0));
        follower.update();
        flowerServo.setPosition(FLOWER_UP_ANGLE / 180.0);
        loopTimer.reset();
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
                -gamepad1.right_stick_x,
                follower.pose().heading()));
        follower.update();

        // ---------- Shooter (gamepad 2) ----------
        boolean shooting = gamepad2.right_trigger_pressed;
        double measuredRpm = shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV;

        // Ramp the speed up while feeding; releasing the trigger resets it
        double dt = loopTimer.seconds();
        loopTimer.reset();
        if (!shooting) {
            boost = 0;
        } else if (gamepad2.b) {
            boost = Math.min(MAX_BOOST, boost + BOOST_PER_SECOND * dt);
        }

        double shooterRpm = 0;
        if (shooting) {
            shooterRpm = SHOOTER_RPM + boost;
        } else if (gamepad2.left_bumper || gamepad2.left_trigger_pressed || gamepad2.right_bumper) {
            shooterRpm = -SHOOTER_REVERSE_RPM;
        }
        shooterMotor.setVelocity(rpmToTicksPerSec(shooterRpm, SHOOTER_TICKS_PER_REV));
        // Readout only; it does not block feeding
        boolean atSpeed = shooting && measuredRpm >= shooterRpm - SHOOTER_RPM_TOLERANCE;

        // ---------- Intake and transfer (gamepad 2) ----------
        int intakeDirection = 0;
        int direction = 0; // -1 = in/forward, 1 = out/reverse
        if (gamepad2.left_trigger_pressed) {
            intakeDirection = -1;
            direction = -1;
        } else if (gamepad2.left_bumper) {
            intakeDirection = 1;
            direction = 1;
        }
        if(gamepad2.b){
            direction = -1;
        } else if (gamepad2.x) {
            direction = 1;
        }
        intakeMotor.setVelocity(rpmToTicksPerSec(intakeDirection * INTAKE_RPM, INTAKE_TICKS_PER_REV));
        transferMotor.setPower(direction * TRANSFER_POWER);

        // ---------- Flower servo (gamepad 2 Y toggles) ----------
        if (gamepad2.y && !lastY) {
            flowerDown = !flowerDown;
        }
        lastY = gamepad2.y;
        double flowerAngle = flowerDown ? FLOWER_DOWN_ANGLE : FLOWER_UP_ANGLE;
        flowerServo.setPosition(flowerAngle / 180.0);

        telemetry.addData("Target RPM", shooterRpm);
        telemetry.addData("Actual RPM", measuredRpm);
        telemetry.addData("Boost", "%.0f", boost);
        telemetry.addData("At speed", atSpeed ? "YES" : "no");
        telemetry.addData("Intake/transfer", direction > 0 ? "IN" : direction < 0 ? "OUT" : "off");
        telemetry.addData("Flower", flowerDown ? "DOWN (%.0f°)" : "UP (%.0f°)", flowerAngle);
        telemetry.update();
    }
}