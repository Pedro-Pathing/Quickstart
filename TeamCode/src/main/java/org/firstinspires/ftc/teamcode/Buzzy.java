package org.firstinspires.ftc.teamcode;

import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.hardware.rev.RevHubOrientationOnRobot;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.IMU;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import com.qualcomm.robotcore.util.Range;

import java.util.List;

import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@TeleOp(name = "Chicken", group = "Test")
//@Disabled
public class Buzzy extends OpMode {

    // Declare OpMode members.
    private DcMotor leftFrontDrive = null;
    private DcMotor leftBackDrive = null;
    private DcMotor rightFrontDrive = null;
    private DcMotor rightBackDrive = null;
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transferMotor = null; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Servo rightServoRamp = null;
    private Servo leftServoRamp = null;
    private VoltageSensor batteryVoltageSensor = null;
    private boolean lastShootPressed = false;
    private String rampState = "not moved yet";

    // IMU member variable for Field-Oriented Control
    private IMU imu = null;

    // Pedro follower: tracks the global field pose (Pinpoint) and drives auto-align paths.
    // The IMU above is still used ONLY for field-centric manual driving.
    private Follower follower = null;
    private boolean usingStoredPose = false;
    private boolean lastAlignPressed = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();
    // Used only when no pose was handed over from auto (e.g. after a power cycle / redeploy).
    private final Pose defaultStartPose = poseFactory.of(56, 8, 90);
    // Left bumper drives to whichever of these is closest.
    private final Pose alignPoseA = poseFactory.of(58.5, 9, 270);
    private final Pose alignPoseB = poseFactory.of(60, 132, 87);
    // Stick deflection that cancels an auto-align and gives control back to the driver
    public static final double STICK_CANCEL_THRESHOLD = 0.1;

    // Limelight hive aiming (hold left trigger). Turns toward the average of all visible AprilTags;
    // the driver keeps control of translation with the left stick.
    private Limelight3A limelight = null;
    public static final double AIM_KP = 0.025;          // turn power per degree of tx error
    public static final double AIM_MAX_TURN = 0.7;     // cap on auto-turn power
    public static final double AIM_TOLERANCE_DEG = 1.0; // stop turning when this close
    private Double lastHiveTx = null;                  // for telemetry


    //2800 ticks/sec = 6000 rpm
    // Velocity Conversion Formulas (for 28 ticks/rev motor):
    // Target Velocity (ticks/sec) = (RPM * TicksPerRev) / 60  ==>  RPM * (28 / 60) == RPM * 0.4667
    // RPM = (Target Velocity * 60) / TicksPerRev              ==>  Velocity * (60 / 28) == Velocity * 2.1429
    public final int LAUNCHER_TARGET_VELOCITY =  1200; // 1325; //2678 RPM
    // Hysteresis band for "ready to launch":
    //  - becomes ready once velocity reaches LAUNCHER_MIN_VELOCITY
    //  - stays ready until velocity drops below LAUNCHER_DROPOUT_VELOCITY
    // The gap between them stops the transfer from chattering on/off when the
    // flywheel hovers near a single threshold.
    public final int LAUNCHER_MIN_VELOCITY = 1185;//1305; // 2796 RPM
    public final int LAUNCHER_DROPOUT_VELOCITY = 1180; //1290; // 2679 RPM
    private boolean launcherReady = false;

    // How far the right trigger must be pulled to count as "shoot"
    // (0.0 = released, 1.0 = fully pulled)
    public static final double SHOOT_TRIGGER_THRESHOLD = 0.5;
    // Transfer motor power used to feed pieces into the launcher once it is at speed
    public static final double TRANSFER_POWER = .85;

    double leftFrontPower;
    double rightFrontPower;
    double leftBackPower;
    double rightBackPower;

    double intakePower;

    @Override
    public void init() {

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
        batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();

        /*
         * Initialize the IMU.
         * Adjust LogoFacingDirection and UsbFacingDirection below to match
         * how your Control Hub or Expansion Hub is mounted on the robot chassis!
         */
        imu = hardwareMap.get(IMU.class, "imu");
        IMU.Parameters parameters = new IMU.Parameters(new RevHubOrientationOnRobot(
                RevHubOrientationOnRobot.LogoFacingDirection.RIGHT,
                RevHubOrientationOnRobot.UsbFacingDirection.FORWARD));
        imu.initialize(parameters);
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
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(90, 0, 0, 12));

        leftIntakeServo.setPower(0);
        rightIntakeServo.setPower(0);

        rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);

        // Ramp servos are optional. They are not moved until X or Y is pressed.
        // Left is mirrored on the robot, so it is reversed (same as AutoPathFlower).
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

        // Follower uses the same drive motors with the same directions (see pedro/Constants.java).
        follower = Constants.create(hardwareMap);
        usingStoredPose = PoseStorage.lastPose != null;
        follower.setPose(usingStoredPose ? PoseStorage.lastPose : defaultStartPose);
        follower.update();
//test
        // Limelight is optional: if it's missing, TeleOp still runs and left trigger just won't aim.
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0); // AprilTag pipeline (same as AutoPath)
            limelight.start();
        } catch (Exception e) {
            limelight = null;
            telemetry.addData("Hardware Warning", "'limelight' missing from config");
        }

        telemetry.addData("Pose source", usingStoredPose ? "From auto" : "DEFAULT (no auto pose)");
        telemetry.addData("Status", "Initialized");
    }

    @Override
    public void init_loop() {
        // Diagnose the auto -> TeleOp pose hand-off:
        //   "Stored pose" = what AutoPath saved.  "Pinpoint pose" = what the odometry is reporting.
        // If they differ, re-send the pose until the Pinpoint accepts it.
        follower.update();
        Pose target = PoseStorage.lastPose != null ? PoseStorage.lastPose : defaultStartPose;
        Pose current = follower.pose();
        boolean matches = Math.hypot(current.x() - target.x(), current.y() - target.y()) < 1.0;
        if (!matches) {
            follower.setPose(target);
            poseRewrites++;
        }
        telemetry.addData("Stored pose", PoseStorage.lastPose == null ? "null"
                : String.format("x %.1f, y %.1f, h %.1f deg", PoseStorage.lastPose.x(),
                        PoseStorage.lastPose.y(), Math.toDegrees(PoseStorage.lastPose.heading())));
        telemetry.addData("Pinpoint pose", "x %.1f, y %.1f, h %.1f deg",
                current.x(), current.y(), Math.toDegrees(current.heading()));
        telemetry.addData("Pose matches", matches);
        telemetry.addData("Pose rewrites", poseRewrites);
        telemetry.addData("Pose source", usingStoredPose ? "From auto" : "DEFAULT (no auto pose)");
    }
    private int poseRewrites = 0;

    @Override
    public void start() {
        if (follower != null) {
            usingStoredPose = PoseStorage.lastPose != null;
            Pose startPose = usingStoredPose ? PoseStorage.lastPose : defaultStartPose;
            follower.setPose(startPose);
            follower.update();
        }
    }

    @Override
    public void loop() {

        /*
         * Pressing Options (or Back on Xbox/F310) resets the zero heading to whichever
         * direction the robot is currently facing. Useful if the IMU drifts during a match.
         */
        if (gamepad1.options) {
            imu.resetYaw();
        }

        follower.update();

        // Left bumper (on press) = auto-drive and align to the closest shooting pose
        boolean alignPressed = gamepad1.left_bumper;
        if (alignPressed && !lastAlignPressed) {
            Pose current = follower.pose();
            Pose target = closestAlignPose(current);
            follower.follow(Paths.line(current, target).linear(current, target));
        }
        lastAlignPressed = alignPressed;

        // Only one thing may drive the wheels each loop: the follower OR manual driving.
        // The follower keeps control while following AND while holding the final pose,
        // until the driver moves a stick.
        boolean autoDriving = follower.following() || follower.holding();
        boolean sticksMoved = Math.abs(gamepad1.left_stick_x) > STICK_CANCEL_THRESHOLD
                || Math.abs(gamepad1.left_stick_y) > STICK_CANCEL_THRESHOLD
                || Math.abs(gamepad1.right_stick_x) > STICK_CANCEL_THRESHOLD;
        // Left trigger held = Limelight hive aim. Also takes over from a bumper auto-align.
        boolean aimHeld = gamepad1.left_trigger > SHOOT_TRIGGER_THRESHOLD;
        if (autoDriving && (sticksMoved || aimHeld)) {
            follower.stop();
            autoDriving = false;
        }
        lastHiveTx = null;
        if (!autoDriving) {
            double rotate = gamepad1.right_stick_x;
            if (aimHeld) {
                lastHiveTx = hiveTx();
                if (lastHiveTx != null) {
                    rotate = aimTurnPower(lastHiveTx);
                }
                // No tags visible -> driver keeps the right stick so they can turn to find the hive.
            }
            mecanumDrive(-gamepad1.left_stick_y, gamepad1.left_stick_x, rotate);
        }

        // A = intake, B = outtake (transferMotor is NOT run here)
        if (gamepad1.a) {
            intakePower = 1.0;
        } else if (gamepad1.b) {
            intakePower = -1.0;
        } else {
            intakePower = 0.0;
        }

        // X = deploy ramp (on the ground), Y = stow ramp (up)
        if (gamepad1.x) {
            setRampPosition(AutoPathFlower.RAMP_DEPLOYED_POSITION);
        } else if (gamepad1.y) {
            setRampPosition(AutoPathFlower.RAMP_STOWED_POSITION);
        }

        // Right trigger = shoot. Runs the transfer motor once the launcher is at speed.
        launch();

        intake.setPower(intakePower);
        leftIntakeServo.setPower(intakePower);
        rightIntakeServo.setPower(intakePower);

        telemetry.addData("Motors", "left (%.2f), right (%.2f)", leftFrontPower, rightFrontPower);
        if (batteryVoltageSensor != null) {
            telemetry.addData("Voltage", "%.2f V", batteryVoltageSensor.getVoltage());
        }
        telemetry.addData("Launcher", "Vel: %.0f, Ready: %b", launcher.getVelocity(), isReadyToLaunch());
        telemetry.addData("Heading", "%.1f deg", Math.toDegrees(imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS)));
        telemetry.addData("Shoot trigger", "%.2f", gamepad1.right_trigger);
        telemetry.addData("Transfer", "%.2f", transferMotor.getPower());
        telemetry.addData("Ramp", rampState);
        Pose pose = follower.pose();
        telemetry.addData("Field pose", "x %.1f, y %.1f, h %.1f deg",
                pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Pose source", usingStoredPose ? "From auto" : "DEFAULT (no auto pose)");
        telemetry.addData("Auto-align", autoDriving ? "ACTIVE (move sticks to cancel)" : "off");
        if (limelight == null) {
            telemetry.addData("Hive aim", "NO LIMELIGHT");
        } else if (!aimHeld) {
            telemetry.addData("Hive aim", "off (hold LT)");
        } else if (lastHiveTx == null) {
            telemetry.addData("Hive aim", "NO TAGS - turn manually");
        } else {
            telemetry.addData("Hive aim", "tx %.1f deg %s", lastHiveTx,
                    Math.abs(lastHiveTx) <= AIM_TOLERANCE_DEG ? "ALIGNED" : "");
        }
    }

    // Average horizontal angle (degrees) to all visible AprilTags, or null if none are seen.
    // Positive tx = tags are to the right of the camera's crosshair.
    private Double hiveTx() {
        if (limelight == null) return null;
        LLResult result = limelight.getLatestResult();
        if (result == null || !result.isValid()) return null;
        List<LLResultTypes.FiducialResult> tags = result.getFiducialResults();
        if (tags == null || tags.isEmpty()) return null;
        double sum = 0;
        for (LLResultTypes.FiducialResult tag : tags) {
            sum += tag.getTargetXDegrees();
        }
        return sum / tags.size();
    }

    // Proportional turn toward the hive. Positive rotate turns the robot right (clockwise)
    // in mecanumDrive(), and positive tx means the hive is to the right, so the signs match.
    // If the robot turns AWAY from the hive on the first test, flip the sign here.
    private double aimTurnPower(double tx) {
        if (Math.abs(tx) <= AIM_TOLERANCE_DEG) return 0;
        return Range.clip(AIM_KP * tx, -AIM_MAX_TURN, AIM_MAX_TURN);
    }

    // Returns whichever align pose is closest (straight-line distance) to the given pose.
    private Pose closestAlignPose(Pose current) {
        double distA = Math.hypot(alignPoseA.x() - current.x(), alignPoseA.y() - current.y());
        double distB = Math.hypot(alignPoseB.x() - current.x(), alignPoseB.y() - current.y());
        return distA <= distB ? alignPoseA : alignPoseB;
    }

    @Override
    public void stop() {
    }

    void mecanumDrive(double forward, double strafe, double rotate) {
        // Read current robot heading in radians from the IMU
        double botHeading = imu.getRobotYawPitchRollAngles().getYaw(AngleUnit.RADIANS);
        double rotX = strafe * Math.cos(-botHeading) - forward * Math.sin(-botHeading);
        double rotY = strafe * Math.sin(-botHeading) + forward * Math.cos(-botHeading);

        // Denominator normalizes motor powers to maximum of 1.0
        double denominator = Math.max(Math.abs(rotY) + Math.abs(rotX) + Math.abs(rotate), 1.0);

        leftFrontPower  = (rotY + rotX + rotate) / denominator;
        leftBackPower   = (rotY - rotX + rotate) / denominator;
        rightFrontPower = (rotY - rotX - rotate) / denominator;
        rightBackPower  = (rotY + rotX - rotate) / denominator;

        leftFrontDrive.setPower(leftFrontPower);
        leftBackDrive.setPower(leftBackPower);
        rightFrontDrive.setPower(rightFrontPower);
        rightBackDrive.setPower(rightBackPower);
    }

        // Rotate drive vector counter to robot's heading to make control Field-Oriented

    boolean isReadyToLaunch() {
        return launcherReady;
    }

    // Call once per loop. Latches ready on at LAUNCHER_MIN_VELOCITY and only
    // releases below LAUNCHER_DROPOUT_VELOCITY (or when the launcher is off).
    void updateLauncherReady(boolean shootPressed) {
        double currentVel = launcher.getVelocity();
        if (!shootPressed) {
            launcherReady = false;
        } else if (!launcherReady && currentVel >= LAUNCHER_MIN_VELOCITY) {
            launcherReady = true;
        } else if (launcherReady && currentVel < LAUNCHER_DROPOUT_VELOCITY) {
            launcherReady = false;
        }
    }

    void launch() {
        boolean shootPressed = gamepad1.right_trigger > SHOOT_TRIGGER_THRESHOLD;

        // On rising edge of the shoot trigger (right when driver starts a launch):
        // Sample clean resting battery voltage and update PIDF coefficients ONCE.
        if (shootPressed && !lastShootPressed && batteryVoltageSensor != null) {
            double restVoltage = batteryVoltageSensor.getVoltage();
            if (restVoltage > 0) {
                double nominalVoltage = 13.0; // Standard nominal FTC battery voltage
                double baseF = 12;
                double compensatedF = baseF * (nominalVoltage / restVoltage);

                launcher.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, 
                    new PIDFCoefficients(90, 0, 0, compensatedF)
                );
            }
        }
        lastShootPressed = shootPressed;

        if (shootPressed) {
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        } else {
            launcher.setVelocity(0);
        }
        updateLauncherReady(shootPressed);

        // D-pad down = manual transfer override (feeds even if the launcher isn't at speed)
        boolean manualTransfer = gamepad1.dpad_down;

        // Transfer runs automatically while shooting at a valid speed, or manually on left trigger
        if ((shootPressed && isReadyToLaunch()) || manualTransfer) {
            transferMotor.setPower(TRANSFER_POWER);
        } else {
            transferMotor.setPower(0);
        }
    }

    /** Sends both ramp servos to the same position (left is reversed in init). */
    private void setRampPosition(double position) {
        if (rightServoRamp != null) rightServoRamp.setPosition(position);
        if (leftServoRamp != null) leftServoRamp.setPosition(position);
        rampState = position == AutoPathFlower.RAMP_DEPLOYED_POSITION ? "DEPLOYED" : "STOWED";
    }
}
