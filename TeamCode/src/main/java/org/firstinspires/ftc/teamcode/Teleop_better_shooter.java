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

@Config
@TeleOp(name = "teleeop2", group = "Teleop")
public class Teleop_better_shooter extends OpMode {

    // =====================================
    // SHOOTER SETTINGS (DASHBOARD-EDITABLE)
    // =====================================

    public static double SHOOTER_RPM = 3700;

    public static double SHOOTER_RPM_TOLERANCE = 150;

    public static double READY_STABLE_MS = 150;

    static final double SHOOTER_TICKS_PER_REV = 28.0;

    static final double SHOOTER_REVERSE_RPM = 500;

    // Existing REV Hub PIDF values
    static final PIDFCoefficients SHOOTER_PIDF =
            new PIDFCoefficients(23.000, 0.000, 0.000, 11.222);

    // =====================================
    // INTAKE AND TRANSFER
    // =====================================

    static final double INTAKE_TICKS_PER_REV = 300;

    static final double INTAKE_RPM = 1100;

    static final double TRANSFER_POWER = 1.0;

    // =====================================
    // FLOWER SERVO
    // =====================================

    static final double FLOWER_UP_ANGLE = 0;

    static final double FLOWER_DOWN_ANGLE = 83;

    // =====================================
    // HARDWARE
    // =====================================

    private Follower follower;

    private DcMotorEx shooterMotor;

    private DcMotorEx intakeMotor;

    private DcMotor transferMotor;

    private Servo flowerServo;

    // =====================================
    // TIMERS
    // =====================================

    private final ElapsedTime speedStableTimer = new ElapsedTime();

    private final ElapsedTime telemetryTimer = new ElapsedTime();

    // =====================================
    // STATE VARIABLES
    // =====================================

    private boolean flowerDown = false;

    private boolean lastY = false;

    private boolean wasWithinTolerance = false;

    private boolean withinTolerance = false;

    private boolean readyToFeed = false;

    private boolean feedBlocked = false;

    private double measuredRpm = 0;

    private double targetRpm = 0;

    private double rpmError = 0;

    private int transferDirection = 0;

    private String shooterState = "OFF";

    // =====================================
    // RPM CONVERSION
    // =====================================

    static double rpmToTicksPerSec(double rpm, double ticksPerRev) {
        return rpm * ticksPerRev / 60.0;
    }

    // =====================================
    // INITIALIZATION
    // =====================================

    @Override
    public void init() {

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        follower = Constants.create(hardwareMap);

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");

        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

        flowerServo = hardwareMap.get(Servo.class, "flowerMotor");

        // Intake
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        // Transfer
        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);

        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        // Shooter
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                SHOOTER_PIDF
        );

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

        telemetry.addLine("Shooter RPM Recovery System Initialized");

        telemetry.update();
    }

    // =====================================
    // START
    // =====================================

    @Override
    public void start() {

        follower.setPose(new Pose(0, 0, 0));

        follower.update();

        flowerServo.setPosition(FLOWER_UP_ANGLE / 180.0);

        speedStableTimer.reset();

        telemetryTimer.reset();
    }

    // =====================================
    // MAIN LOOP
    // =====================================

    @Override
    public void loop() {

        // =================================
        // DRIVE - GAMEPAD 1
        // =================================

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

        // =================================
        // SHOOTER CONTROL
        // =================================

        // Analog trigger check
        boolean shooting = gamepad2.right_trigger > 0.1;

        // Read actual RPM
        measuredRpm =
                shooterMotor.getVelocity()
                        * 60.0 / SHOOTER_TICKS_PER_REV;

        // Determine commanded RPM
        targetRpm = 0;

        if (shooting) {

            // Never add a boost to the requested target
            targetRpm = SHOOTER_RPM;

        } else if (
                gamepad2.left_bumper ||
                        gamepad2.left_trigger > 0.1 ||
                        gamepad2.right_bumper
        ) {

            targetRpm = -SHOOTER_REVERSE_RPM;
        }

        // Send velocity command to REV Hub
        shooterMotor.setVelocity(
                rpmToTicksPerSec(
                        targetRpm,
                        SHOOTER_TICKS_PER_REV
                )
        );

        // =================================
        // RPM RECOVERY MONITORING
        // =================================

        if (shooting) {

            rpmError = targetRpm - measuredRpm;

            withinTolerance =
                    Math.abs(rpmError) <= SHOOTER_RPM_TOLERANCE;

            // Start stability timing when entering tolerance
            if (withinTolerance && !wasWithinTolerance) {

                speedStableTimer.reset();

            }

            // RPM has dropped outside the acceptable range
            if (!withinTolerance) {

                speedStableTimer.reset();

            }

            wasWithinTolerance = withinTolerance;

            // Require stable RPM before allowing another ball
            readyToFeed =
                    withinTolerance &&
                            speedStableTimer.milliseconds() >= READY_STABLE_MS;

        } else {

            rpmError = 0;

            withinTolerance = false;

            readyToFeed = false;

            wasWithinTolerance = false;

            speedStableTimer.reset();
        }

        // =================================
        // SHOOTER STATE
        // =================================

        if (targetRpm == 0) {

            shooterState = "OFF";

        } else if (targetRpm < 0) {

            shooterState = "REVERSING";

        } else if (
                measuredRpm > targetRpm + SHOOTER_RPM_TOLERANCE
        ) {

            shooterState = "OVERSPEED";

        } else if (readyToFeed) {

            shooterState = "READY";

        } else if (
                measuredRpm < targetRpm - SHOOTER_RPM_TOLERANCE
        ) {

            shooterState = "RECOVERING / SPINNING UP";

        } else {

            shooterState = "STABILIZING";
        }

        // =================================
        // INTAKE AND TRANSFER
        // =================================

        int intakeDirection = 0;

        transferDirection = 0;

        // Intake and transfer controls
        if (gamepad2.left_trigger > 0.1) {

            intakeDirection = -1;

            transferDirection = -1;

        } else if (gamepad2.left_bumper) {

            intakeDirection = 1;

            transferDirection = 1;
        }

        // Manual feed and reverse
        if (gamepad2.b) {

            transferDirection = -1;

        } else if (gamepad2.x) {

            transferDirection = 1;
        }

        // =================================
        // AUTOMATIC FEED PROTECTION
        // =================================

        feedBlocked =
                gamepad2.b &&
                        shooting &&
                        !readyToFeed;

        // Pause forward feeding when RPM is recovering
        if (feedBlocked) {

            transferDirection = 0;
        }

        // Run intake
        intakeMotor.setVelocity(
                rpmToTicksPerSec(
                        intakeDirection * INTAKE_RPM,
                        INTAKE_TICKS_PER_REV
                )
        );

        // Run transfer
        transferMotor.setPower(
                transferDirection * TRANSFER_POWER
        );

        // =================================
        // FLOWER SERVO
        // =====================================

        if (gamepad2.y && !lastY) {

            flowerDown = !flowerDown;
        }

        lastY = gamepad2.y;

        double flowerAngle = flowerDown
                ? FLOWER_DOWN_ANGLE
                : FLOWER_UP_ANGLE;

        flowerServo.setPosition(flowerAngle / 180.0);

        // =================================
        // DASHBOARD TELEMETRY
        // =================================

        // Update dashboard at 10 Hz
        if (telemetryTimer.milliseconds() >= 100) {

            telemetryTimer.reset();

            telemetry.addData("========== SHOOTER ==========", "");

            telemetry.addData("Shooter State", shooterState);

            telemetry.addData("Target RPM", "%.0f", targetRpm);

            telemetry.addData("Actual RPM", "%.0f", measuredRpm);

            telemetry.addData("RPM Error", "%.0f", rpmError);

            telemetry.addData("Within Tolerance", withinTolerance);

            telemetry.addData("Ready To Feed", readyToFeed);

            telemetry.addData(
                    "Stable Time (ms)",
                    "%.0f",
                    speedStableTimer.milliseconds()
            );

            telemetry.addData(
                    "Feed Blocked",
                    feedBlocked
            );

            telemetry.addData("========== TRANSFER ==========", "");

            telemetry.addData(
                    "Transfer",
                    transferDirection > 0 ? "REVERSE" :
                            transferDirection < 0 ? "FORWARD" : "STOPPED"
            );

            telemetry.addData(
                    "Intake",
                    intakeDirection == 0 ? "OFF" :
                            intakeDirection > 0 ? "FORWARD" : "REVERSE"
            );

            telemetry.addData("========== FLOWER ==========", "");

            telemetry.addData(
                    "Flower",
                    flowerDown ? "DOWN" : "UP"
            );

            telemetry.update();
        }
    }
}