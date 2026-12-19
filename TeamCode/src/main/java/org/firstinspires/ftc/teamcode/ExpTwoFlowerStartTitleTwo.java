package org.firstinspires.ftc.teamcode;

import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.*;
import static com.pedropathing.ivy.pedro.PedroCommands.*;
import static com.qualcomm.robotcore.hardware.DcMotor.ZeroPowerBehavior.BRAKE;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;
@Disabled
@Autonomous(name = "ExpTwoFlowerStartTitleTwo", group = "Autonomous")
public class ExpTwoFlowerStartTitleTwo extends LinearOpMode {

    private Follower follower;

    // Hardware Members (Buzzy Setup)
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transferMotor = null; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private Servo rightServoRamp = null;
    private Servo leftServoRamp = null;
    private VoltageSensor batteryVoltageSensor = null;

    // Vision Members (Limelight & AprilTag)
    private Limelight3A limelight = null;
    private AprilTagProcessor aprilTag = null;
    private VisionPortal visionPortal = null;

    // Launcher Constants
    public static final int LAUNCHER_TARGET_VELOCITY = 1200; // 2678 RPM
    // Only feed a ball when the launcher is at speed (same values as the Chicken TeleOp).
    // Feeding starts at LAUNCHER_MIN_VELOCITY and pauses if speed drops below
    // LAUNCHER_DROPOUT_VELOCITY, so the flywheel recovers before the next ball.
    public static final int LAUNCHER_MIN_VELOCITY = 1185;
    public static final int LAUNCHER_DROPOUT_VELOCITY = 1180;
    public static final double LAUNCHER_SPINUP_TIMEOUT_MS = 1500; // max wait for speed before feeding
    public static final double SHOOT_FEED_MS = 3500;               // how long to feed balls per volley
    private boolean feeding = false;

    // Ramp Extension Servo Positions (0.0-1.0 of servo range).
    // Measured on the robot with Ramp_Servo_Test: 0.1 = stowed (up), 0.8 = deployed (on the ground).
    public static final double RAMP_STOWED_POSITION = 0.1;
    public static final double RAMP_DEPLOYED_POSITION = 0.6;

    // Spin-up wait used before the first (preload) shot.
    public static final double FIRST_SHOT_SPINUP_TIMEOUT_MS = 2000;
    // How long to look for an AprilTag after BackupFlower_CheckTags.
    public static final double TAG_SEARCH_MS = 1200;
    // Set true if we shot at the CheckTags spot, so we skip the shot after CheckTags_FarShot.
    private boolean shotAtCheckTags = false;

    // Pedro Pathing Pose Definitions
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(34.5, 9, 270);
    private final Pose point1 = poseFactory.of(32, 21.6451, 240); //changed to 240 from 225
    private final Pose postShootFlowerLineUpStart = poseFactory.of(32, 21.6451, 225);
    private final Pose postShootFlowerLineUp = poseFactory.of(32, 47, 180);
    private final Pose flowerLineUpIntoFlower = poseFactory.of(10, 47, 180);
    private final Pose intoFlowerBackUp = poseFactory.of(22.8112, 47, 180);
    private final Pose backUpFlowerCheckTagsStart = poseFactory.of(22.8112, 47, 180);
    private final Pose backUpFlowerCheckTags = poseFactory.of(32, 21.7053, 225);
    private final Pose checkTagsFarShotStart = poseFactory.of(32, 21.7053, 225);
    private final Pose checkTagsFarShot = poseFactory.of(31.9684, 119.191, 135);
    private final Pose checkTagsFarShotControl1 = poseFactory.of(0, 44.4858, 0);
    private final Pose checkTagsFarShotControl2 = poseFactory.of(37.9512, 77.159, 0);
    private final Pose afterShotFlowerLineUpStart = poseFactory.of(31.9684, 119.191, 135);
    private final Pose afterShotFlowerLineUp = poseFactory.of(46.775, 111, 90);
    private final Pose flowerLineUpIntoFlower_2Start = poseFactory.of(46.775, 111, 90);
    private final Pose flowerLineUpIntoFlower_2 = poseFactory.of(47, 132, 90);
    private final Pose intoFlowerBackUp_2 = poseFactory.of(47, 111, 90);
    private final Pose backupShootStart = poseFactory.of(47, 111, 90);
    private final Pose backupShoot = poseFactory.of(32.003, 119.0261, 135);
    private final Pose parkStart = poseFactory.of(32.003, 119.0261, 135);
    private final Pose park = poseFactory.of(9.9835, 120.757, 90);

    /**
     * Builds the Autonomous Ivy Command Structure.
     */
    public Command autoRoutine() {
        // After CheckTags: shoot only if a tag was seen during the search window.
        Command shootIfTagSeen = conditional(
                this::seesAprilTag,
                sequential(
                        shootVolley(),
                        instant(() -> shotAtCheckTags = true)
                ),
                instant(() -> {}) // no tag: save the shot for after CheckTags_FarShot
        );

        // After CheckTags_FarShot: shoot only if we did not already shoot at CheckTags.
        Command shootIfNotShotYet = conditional(
                () -> !shotAtCheckTags,
                shootVolley(),
                instant(() -> {})
        );

        return sequential(
                instant(() -> shotAtCheckTags = false),

                // 1. Path 1 with the flywheel spinning up on the way
                instant(this::startLauncher),
                follow(follower, path1()),

                // Preload shot: wait up to 2 s for speed, then feed
                shootVolley(FIRST_SHOT_SPINUP_TIMEOUT_MS),
                instant(this::stopFullShooting),

                // 2. Line up on the first flower, deploy ramp, then drive in with intake running
                follow(follower, postShootFlowerLineUp()),
                instant(this::deployRamp),
                waitMs(500), // let the ramp finish deploying
                instant(this::startIntake),
                follow(follower, flowerLineUpIntoFlower()),
                waitMs(2000), // pause in the flower to collect balls

                // 3. Back out of the flower, then stow the ramp before the next path
                follow(follower, intoFlowerBackUp()),
                instant(this::stowRamp),
                waitMs(350), // let the ramp finish stowing

                // 4. Drive to the CheckTags spot, spinning the launcher up on the way
                instant(this::stopIntake),
                instant(this::startLauncher),
                follow(follower, backUpFlowerCheckTags()),

                // Look for an AprilTag for up to 1200 ms (stops early as soon as one is seen)
                race(waitMs(TAG_SEARCH_MS), waitUntil(this::seesAprilTag)),
                shootIfTagSeen,
                instant(this::stopTransfer), // keep the launcher spinning for the far shot

                // 5. Drive to the far shot; shoot there only if we didn't shoot at CheckTags
                follow(follower, checkTagsFarShot()),
                shootIfNotShotYet,
                instant(this::stopFullShooting),

                // 6. Line up on the 2nd flower, deploy ramp, then drive in with intake running
                follow(follower, afterShotFlowerLineUp()),
                instant(this::deployRamp),
                waitMs(500), // let the ramp finish deploying
                instant(this::startIntake),
                follow(follower, flowerLineUpIntoFlower_2()),
                waitMs(2000), // pause in the flower to collect balls

                // 7. Back out of the flower, then stow the ramp before the next path
                follow(follower, intoFlowerBackUp_2()),
                instant(this::stowRamp),
                waitMs(350), // let the ramp finish stowing

                // 8. Drive to the shooting spot with the launcher spinning up, then shoot
                instant(this::stopIntake),
                instant(this::startLauncher),
                follow(follower, backupShoot()),
                shootVolley(),
                instant(this::stopFullShooting),

                // 9. Park
                follow(follower, park()),

                // Final cleanup
                instant(() -> {
                    stopFullShooting();
                    stopIntake();
                })
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Hardware initialization (Buzzy Setup & Vision)
        initHardware();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();


        // Save start pose to PoseStorage immediately on init
        PoseStorage.lastPose = start;

        telemetry.addData("Status", "Initialized ExpTwoFlowerStartTitleTwo");
        telemetry.update();

        waitForStart();

        // Schedule Ivy autonomous command sequence
        Scheduler.schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // Save every loop so TeleOp gets a recent pose even if auto is stopped early.
            // Skip readings taken while stopping: once stop is requested the OpMode thread is
            // interrupted and the Pinpoint's I2C read can come back as all zeros.
            Pose current = follower.pose();
            if (!isStopRequested() && isPlausiblePose(current, PoseStorage.lastPose)) {
                PoseStorage.lastPose = current;
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("AprilTags Seen", seesAprilTag());
            if (launcher != null) {
                telemetry.addData("Launcher velocity", "%.0f (target %d)", launcher.getVelocity(), LAUNCHER_TARGET_VELOCITY);
                telemetry.addData("Feeding", feeding);
            }

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }

        // Don't save again here: the loop already stored the last good pose, and a read made
        // after stop can be all zeros.

        // Log what was handed to TeleOp (visible in logcat as "PoseStorage").
        android.util.Log.i("PoseStorage", "Auto saved pose: " + PoseStorage.lastPose);

        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    // ----------------------------------------------------------------------------------
    // HARDWARE HELPER METHODS
    // ----------------------------------------------------------------------------------

    private void initHardware() {
        // Each device gets its own try/catch so one missing device can't
        // prevent the others (e.g. the launcher) from initializing.
        try {
            intake = hardwareMap.get(DcMotor.class, "intake");
            intake.setZeroPowerBehavior(BRAKE);
        } catch (Exception e) {
            intake = null;
            telemetry.addData("Hardware Warning", "'intake' missing from config");
        }

        try {
            transferMotor = hardwareMap.get(DcMotor.class, "intakeMotor");
            transferMotor.setZeroPowerBehavior(BRAKE);
            transferMotor.setPower(0);
        } catch (Exception e) {
            transferMotor = null;
            telemetry.addData("Hardware Warning", "'intakeMotor' (transfer) missing from config");
        }

        try {
            launcher = hardwareMap.get(DcMotorEx.class, "launcher");
            launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(100, 0, 0, 12));
        } catch (Exception e) {
            launcher = null;
            telemetry.addData("Hardware Warning", "'launcher' missing from config");
        }

        try {
            leftIntakeServo = hardwareMap.get(CRServo.class, "leftIntakeServo");
            leftIntakeServo.setPower(0);
        } catch (Exception e) {
            leftIntakeServo = null;
            telemetry.addData("Hardware Warning", "'leftIntakeServo' missing from config");
        }

        try {
            rightIntakeServo = hardwareMap.get(CRServo.class, "rightIntakeServo");
            rightIntakeServo.setDirection(DcMotorSimple.Direction.REVERSE);
            rightIntakeServo.setPower(0);
        } catch (Exception e) {
            rightIntakeServo = null;
            telemetry.addData("Hardware Warning", "'rightIntakeServo' missing from config");
        }

        // Dummy servo (no longer physically on the robot) -- optional, no warning if absent.
        try {
            windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
            windmillServo.setDirection(DcMotorSimple.Direction.REVERSE);
            windmillServo.setPower(0);
        } catch (Exception e) {
            windmillServo = null;
        }

        // Ramp extension servos: start stowed.
        // The left servo is mirrored on the robot, so it is reversed so both use the same positions.
        try {
            rightServoRamp = hardwareMap.get(Servo.class, "rightServoRamp");
            rightServoRamp.setPosition(RAMP_STOWED_POSITION);
        } catch (Exception e) {
            rightServoRamp = null;
            telemetry.addData("Hardware Warning", "'rightServoRamp' missing from config");
        }

        try {
            leftServoRamp = hardwareMap.get(Servo.class, "leftServoRamp");
            leftServoRamp.setDirection(Servo.Direction.REVERSE);
            leftServoRamp.setPosition(RAMP_STOWED_POSITION);
        } catch (Exception e) {
            leftServoRamp = null;
            telemetry.addData("Hardware Warning", "'leftServoRamp' missing from config");
        }

        try {
            batteryVoltageSensor = hardwareMap.voltageSensor.iterator().next();
        } catch (Exception e) {
            batteryVoltageSensor = null;
        }

        // Initialize Limelight or VisionPortal AprilTag detector
        try {
            limelight = hardwareMap.get(Limelight3A.class, "limelight");
            limelight.pipelineSwitch(0);
            limelight.start();
        } catch (Exception e) {
            limelight = null;
        }

        if (limelight == null) {
            try {
                aprilTag = new AprilTagProcessor.Builder().build();
                visionPortal = new VisionPortal.Builder()
                        .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                        .addProcessor(aprilTag)
                        .build();
            } catch (Exception e) {
                aprilTag = null;
                visionPortal = null;
            }
        }
    }

    // Rejects bad odometry reads: NaN, an exact (0,0,0) (a zeroed I2C read; real readings are never
    // exactly zero), or a jump of more than 12 inches since the last saved pose (impossible in one loop).
    private boolean isPlausiblePose(Pose p, Pose previous) {
        if (p == null || Double.isNaN(p.x()) || Double.isNaN(p.y()) || Double.isNaN(p.heading())) {
            return false;
        }
        if (p.x() == 0 && p.y() == 0 && p.heading() == 0) {
            return false;
        }
        return previous == null || Math.hypot(p.x() - previous.x(), p.y() - previous.y()) < 12.0;
    }

    private boolean seesAprilTag() {
        if (limelight != null) {
            LLResult result = limelight.getLatestResult();
            if (result != null && result.isValid() && !result.getFiducialResults().isEmpty()) {
                return true;
            }
        }
        if (aprilTag != null) {
            List<AprilTagDetection> currentDetections = aprilTag.getDetections();
            return !currentDetections.isEmpty();
        }
        return false;
    }

    private void startLauncher() {
        if (launcher != null) {
            if (batteryVoltageSensor != null) {
                double restVoltage = batteryVoltageSensor.getVoltage();
                if (restVoltage > 0) {
                    double compensatedF = 12 * (13.0 / restVoltage);
                    launcher.setPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER,
                            new PIDFCoefficients(100, 0, 0, compensatedF)
                    );
                }
            }
            launcher.setVelocity(LAUNCHER_TARGET_VELOCITY);
        }
    }

    private void stopLauncher() {
        if (launcher != null) {
            launcher.setVelocity(0);
        }
    }

    private void startIntake() {
        if (intake != null) intake.setPower(1.0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(1.0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(1.0);
    }

    private void stopIntake() {
        if (intake != null) intake.setPower(0);
        if (leftIntakeServo != null) leftIntakeServo.setPower(0);
        if (rightIntakeServo != null) rightIntakeServo.setPower(0);
    }

    private void startTransfer() {
        if (windmillServo != null) windmillServo.setPower(1.0);
        if (transferMotor != null) transferMotor.setPower(.85);
    }

    private void stopTransfer() {
        if (windmillServo != null) windmillServo.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
    }

    private boolean launcherAtSpeed() {
        return launcher != null && launcher.getVelocity() >= LAUNCHER_MIN_VELOCITY;
    }

    // Called every loop while shooting: runs the transfer only while the launcher is at speed.
    private void feedWhenAtSpeed() {
        if (launcher == null) return;
        double velocity = launcher.getVelocity();
        if (!feeding && velocity >= LAUNCHER_MIN_VELOCITY) {
            feeding = true;
        } else if (feeding && velocity < LAUNCHER_DROPOUT_VELOCITY) {
            feeding = false;
        }
        if (feeding) startTransfer(); else stopTransfer();
    }

    /**
     * Waits (up to LAUNCHER_SPINUP_TIMEOUT_MS) for the launcher to reach speed, then feeds for
     * SHOOT_FEED_MS, pausing the transfer whenever the flywheel slows down after a shot.
     * The launcher must already be started. Leaves the launcher running; stops the transfer.
     */
    private Command shootVolley() {
        return shootVolley(LAUNCHER_SPINUP_TIMEOUT_MS);
    }

    // Same as shootVolley(), but waits up to spinupTimeoutMs for the launcher to reach speed.
    private Command shootVolley(double spinupTimeoutMs) {
        return sequential(
                race(waitMs(spinupTimeoutMs), waitUntil(this::launcherAtSpeed)),
                instant(() -> feeding = false),
                race(waitMs(SHOOT_FEED_MS), infinite(this::feedWhenAtSpeed)),
                instant(this::stopTransfer)
        );
    }

    private void stopFullShooting() {
        stopLauncher();
        stopTransfer();
    }

    // Moves the ramp extension out to 90 degrees.
    private void deployRamp() {
        if (rightServoRamp != null) rightServoRamp.setPosition(RAMP_DEPLOYED_POSITION);
        if (leftServoRamp != null) leftServoRamp.setPosition(RAMP_DEPLOYED_POSITION);
    }

    // Moves the ramp extension back to 0 degrees.
    private void stowRamp() {
        if (rightServoRamp != null) rightServoRamp.setPosition(RAMP_STOWED_POSITION);
        if (leftServoRamp != null) leftServoRamp.setPosition(RAMP_STOWED_POSITION);
    }

    // ----------------------------------------------------------------------------------
    // PEDRO PATH DEFINITIONS
    // ----------------------------------------------------------------------------------

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path postShootFlowerLineUp() {
        return Paths.line(postShootFlowerLineUpStart, postShootFlowerLineUp).linear(postShootFlowerLineUpStart, postShootFlowerLineUp);
    }

    public Path flowerLineUpIntoFlower() {
        return Paths.line(postShootFlowerLineUp, flowerLineUpIntoFlower).tangent();
    }

    public Path intoFlowerBackUp() {
        return Paths.line(flowerLineUpIntoFlower, intoFlowerBackUp).reverseTangent();
    }

    public Path backUpFlowerCheckTags() {
        return Paths.line(backUpFlowerCheckTagsStart, backUpFlowerCheckTags).linear(backUpFlowerCheckTagsStart, backUpFlowerCheckTags);
    }

    public Path checkTagsFarShot() {
        return Paths.curve(checkTagsFarShotStart, checkTagsFarShotControl1, checkTagsFarShotControl2, checkTagsFarShot).linear(checkTagsFarShotStart, checkTagsFarShot);
    }

    public Path afterShotFlowerLineUp() {
        return Paths.line(afterShotFlowerLineUpStart, afterShotFlowerLineUp).linear(afterShotFlowerLineUpStart, afterShotFlowerLineUp);
    }

    public Path flowerLineUpIntoFlower_2() {
        return Paths.line(flowerLineUpIntoFlower_2Start, flowerLineUpIntoFlower_2).linear(flowerLineUpIntoFlower_2Start, flowerLineUpIntoFlower_2);
    }

    public Path intoFlowerBackUp_2() {
        return Paths.line(flowerLineUpIntoFlower_2, intoFlowerBackUp_2).reverseTangent();
    }

    public Path backupShoot() {
        return Paths.line(backupShootStart, backupShoot).linear(backupShootStart, backupShoot);
    }

    public Path park() {
        return Paths.line(parkStart, park).linear(parkStart, park);
    }
}
