package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;

/**
 * Shooter tuning TeleOp. Drives and shoots like the "Chicken" TeleOp (Buzzy.java), but every
 * launcher number is editable live in FTC Dashboard (http://192.168.43.1:8080/dash), and Back
 * runs the same timed volley the auto (AutoPathFlower) uses.
 *
 * Not included from Chicken: Pedro auto-align (left bumper) and Limelight hive aim (left trigger).
 *
 * Controls (gamepad1) - same as Chicken unless marked TEST:
 *   Sticks          field-centric drive        Options   reset heading
 *   A / B           intake / outtake           X / Y     deploy / stow ramp
 *   Right trigger   shoot (spin up, feed only while at speed)
 *   D-pad down      manual transfer (feeds even if not at speed)
 *   TEST RB / LB    target velocity +/- VELOCITY_STEP
 *   TEST Back       auto-style volley: spin up (max SPINUP_TIMEOUT_MS), then feed for FEED_MS
 *
 * Graph "Actual Velocity", "Target Velocity", "Min Velocity" and "Dropout Velocity" together in
 * the Dashboard to see how far each shot pulls the flywheel down and how long it takes to recover.
 */
@Disabled
@Config
@TeleOp(name = "Shooter_Test", group = "Test")
public class BuzzyTest extends LinearOpMode {

    // ---- Launcher tuning (editable live in FTC Dashboard). Defaults match Buzzy.java. ----
    public static int TARGET_VELOCITY = 1260;   // ticks/sec (1260 = 2700 RPM on a 28 tick/rev motor)
    public static int MIN_VELOCITY = 1245;      // start feeding at or above this
    public static int DROPOUT_VELOCITY = 1230;  // pause feeding below this
    public static int VELOCITY_STEP = 10;       // RB / LB adjustment
    public static double LAUNCHER_P = 40;
    public static double BASE_F = 13;           // F at NOMINAL_VOLTAGE
    public static double NOMINAL_VOLTAGE = 13.0;
    public static double TRANSFER_POWER = 0.85;
    public static boolean RUN_WINDMILL_WITH_TRANSFER = false; // auto runs it, Chicken does not

    // ---- Auto-style volley (matches AutoPathFlower) ----
    public static double SPINUP_TIMEOUT_MS = AutoPathFlower.LAUNCHER_SPINUP_TIMEOUT_MS;
    public static double FEED_MS = AutoPathFlower.SHOOT_FEED_MS;

    public static final double SHOOT_TRIGGER_THRESHOLD = 0.5;

    // Hardware
    private DcMotor leftFrontDrive, leftBackDrive, rightFrontDrive, rightBackDrive;
    private DcMotorEx launcher;
    private DcMotor intake;
    private DcMotor transferMotor; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo, rightIntakeServo, windmillServo;
    private Servo rightServoRamp, leftServoRamp;
    private VoltageSensor batteryVoltageSensor;
    private IMU imu;

    // State
    private boolean launcherReady = false;
    private boolean lastSpinning = false;
    private boolean lastRB = false, lastLB = false, lastBack = false;
    private String rampState = "not moved yet";
    private double appliedF = BASE_F;
    private double lowestVelocityWhileShooting = Double.NaN;

    private enum VolleyState { IDLE, SPINUP, FEED }
    private VolleyState volleyState = VolleyState.IDLE;
    private final ElapsedTime volleyTimer = new ElapsedTime();

    @Override
    public void runOpMode() {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        // ---------------- HARDWARE (same names and directions as Buzzy.java) ----------------
        leftFrontDrive = hardwareMap.get(DcMotor.class, "fl");
        rightFrontDrive = hardwareMap.get(DcMotor.class, "fr");
        leftBackDrive = hardwareMap.get(DcMotor.class, "bl");
        rightBackDrive = hardwareMap.get(DcMotor.class, "br");
        intake = hardwareMap.get(DcMotor.class, "intake");
        transferMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
        rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");

        try {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            batteryVoltageSensor = null;
        }

        imu = hardwareMap.get(IMU.class, "imu");
        imu.initialize(new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD)));
        imu.resetYaw();

        leftFrontDrive.setDirection(DcMotor.Direction.REVERSE);
        rightFrontDrive.setDirection(DcMotor.Direction.FORWARD);
        leftBackDrive.setDirection(DcMotor.Direction.REVERSE);
        rightBackDrive.setDirection(DcMotor.Direction.FORWARD);

        leftFrontDrive.setZeroPowerBehavior(BRAKE);
        rightFrontDrive.setZeroPowerBehavior(BRAKE);
        leftBackDrive.setZeroPowerBehavior(BRAKE);
        rightBackDrive.setZeroPowerBehavior(BRAKE);
        intake.setZeroPowerBehavior(BRAKE);
        transferMotor.setZeroPowerBehavior(BRAKE);

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, 0, 0, BASE_F));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);
        windmillServo.setPower(0);
        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
        windmillServo.setDirection(DcMotorSimple.Direction.REVERSE); // same as AutoPathFlower

        // Ramp servos are optional and are not moved until X or Y is pressed.
        try {
            rightServoRamp = hardwareMap.get(Servo.class, "rightServoRamp");
        } catch (Exception e) {
            rightServoRamp = null;
            telemetry.addData("Hardware Warning", "'rightServoRamp' missing from config");
        }
        try {
            leftServoRamp = hardwareMap.get(Servo.class, "leftServoRamp");
            leftServoRamp.setDirection(Servo.Direction.REVERSE);
        } catch (Exception e) {
            leftServoRamp = null;
            telemetry.addData("Hardware Warning", "'leftServoRamp' missing from config");
        }

        telemetry.addData("Status", "Initialized. FTC Dashboard: 192.168.43.1:8080/dash");
        telemetry.update();

        waitForStart();

        // ---------------- MAIN LOOP ----------------
        while (opModeIsActive()) {
            if (gamepad1.options) {
                imu.resetYaw();
            }

            mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, gamepad1.right_stick_x);

            // A = intake, B = outtake
            double intakePower = gamepad1.a ? 1.0 : gamepad1.b ? -1.0 : 0.0;
            intake.setPower(intakePower);
            leftIntakeServo.setPower(intakePower);
            rightIntakeServo.setPower(intakePower);

            // X = deploy ramp, Y = stow ramp
            if (gamepad1.x) {
                setRampPosition(AutoPathFlower.RAMP_DEPLOYED_POSITION);
            } else if (gamepad1.y) {
                setRampPosition(AutoPathFlower.RAMP_STOWED_POSITION);
            }

            // RB / LB = adjust target velocity
            if (gamepad1.right_bumper && !lastRB) TARGET_VELOCITY += VELOCITY_STEP;
            if (gamepad1.left_bumper && !lastLB) TARGET_VELOCITY = Math.max(0, TARGET_VELOCITY - VELOCITY_STEP);
            lastRB = gamepad1.right_bumper;
            lastLB = gamepad1.left_bumper;

            // Back = start an auto-style volley (press again to cancel)
            if (gamepad1.back && !lastBack) {
                volleyState = volleyState == VolleyState.IDLE ? VolleyState.SPINUP : VolleyState.IDLE;
                volleyTimer.reset();
            }
            lastBack = gamepad1.back;

            shoot();

            // ---------------- TELEMETRY (graph these in Dashboard) ----------------
            double velocity = launcher.getVelocity();
            telemetry.addData("Target Velocity", TARGET_VELOCITY);
            telemetry.addData("Actual Velocity", velocity);
            telemetry.addData("Min Velocity", MIN_VELOCITY);
            telemetry.addData("Dropout Velocity", DROPOUT_VELOCITY);
            telemetry.addData("Velocity Error", TARGET_VELOCITY - velocity);
            telemetry.addData("Lowest Velocity This Shot", lowestVelocityWhileShooting);
            telemetry.addData("Ready (feeding)", launcherReady ? 1 : 0);
            telemetry.addData("Transfer Power", transferMotor.getPower());
            telemetry.addData("Volley", volleyState);
            telemetry.addData("Applied F", appliedF);
            if (batteryVoltageSensor != null) {
                telemetry.addData("Battery Voltage", batteryVoltageSensor.getVoltage());
            }
            telemetry.addData("Ramp", rampState);
            telemetry.addData("Heading Deg",
                    Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)));
            telemetry.update();
        }
    }

    /**
     * Shooting logic. Right trigger works like Chicken; Back runs the auto's volley.
     * Both spin the launcher and feed only while it is in the MIN / DROPOUT band.
     */
    private void shoot() {
        boolean triggerShoot = gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;

        // Advance the auto-style volley
        boolean volleyFeedAllowed = false;
        if (volleyState == VolleyState.SPINUP) {
            if (launcher.getVelocity() >= MIN_VELOCITY || volleyTimer.milliseconds() >= SPINUP_TIMEOUT_MS) {
                volleyState = VolleyState.FEED;
                launcherReady = false;
                volleyTimer.reset();
            }
        } else if (volleyState == VolleyState.FEED) {
            if (volleyTimer.milliseconds() >= FEED_MS) {
                volleyState = VolleyState.IDLE;
            } else {
                volleyFeedAllowed = true;
            }
        }

        boolean spinning = triggerShoot || volleyState != VolleyState.IDLE;
        boolean feedAllowed = triggerShoot || volleyFeedAllowed;

        // When the launcher starts: sample resting voltage and set the compensated F once
        // (same as Chicken and the auto).
        if (spinning && !lastSpinning) {
            appliedF = BASE_F;
            if (batteryVoltageSensor != null) {
                double restVoltage = batteryVoltageSensor.getVoltage();
                if (restVoltage > 0) appliedF = BASE_F * (NOMINAL_VOLTAGE / restVoltage);
            }
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                    new PIDFCoefficients(LAUNCHER_P, 0, 0, appliedF));
            lowestVelocityWhileShooting = Double.NaN;
        }
        lastSpinning = spinning;

        launcher.setVelocity(spinning ? TARGET_VELOCITY : 0);

        // Hysteresis: latch ready at MIN_VELOCITY, release below DROPOUT_VELOCITY
        double velocity = launcher.getVelocity();
        if (!feedAllowed) {
            launcherReady = false;
        } else if (!launcherReady && velocity >= MIN_VELOCITY) {
            launcherReady = true;
        } else if (launcherReady && velocity < DROPOUT_VELOCITY) {
            launcherReady = false;
        }

        // Track how far the flywheel dips once feeding has started
        if (feedAllowed && (launcherReady || !Double.isNaN(lowestVelocityWhileShooting))) {
            if (Double.isNaN(lowestVelocityWhileShooting) || velocity < lowestVelocityWhileShooting) {
                lowestVelocityWhileShooting = velocity;
            }
        }

        boolean feed = (feedAllowed && launcherReady) || gamepad1.dpad_down;
        transferMotor.setPower(feed ? TRANSFER_POWER : 0);
        windmillServo.setPower(feed && RUN_WINDMILL_WITH_TRANSFER ? 1.0 : 0);
    }

    private void setRampPosition(double position) {
        if (rightServoRamp != null) rightServoRamp.setPosition(position);
        if (leftServoRamp != null) leftServoRamp.setPosition(position);
        rampState = position == AutoPathFlower.RAMP_DEPLOYED_POSITION ? "DEPLOYED" : "STOWED";
    }

    private void mecanumDrive(double forward, double strafe, double rotate) {
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);

        // Rotate drive vector counter to robot's heading to make control Field-Oriented
        double rotX = strafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotY = strafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rotate), 1.0);

        leftFrontDrive.setPower((rotY + rotX + rotate) / denominator);
        leftBackDrive.setPower((rotY - rotX + rotate) / denominator);
        rightFrontDrive.setPower((rotY - rotX - rotate) / denominator);
        rightBackDrive.setPower((rotY + rotX - rotate) / denominator);
    }
}
