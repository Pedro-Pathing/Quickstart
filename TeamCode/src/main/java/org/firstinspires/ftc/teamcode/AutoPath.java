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
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.List;

@Disabled
@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    private Follower follower;

    // Hardware Members (Buzzy Setup)
    private DcMotorEx launcher = null;
    private DcMotor intake = null;
    private DcMotor transferMotor = null; // configured as "intakeMotor" on the robot
    private CRServo leftIntakeServo = null;
    private CRServo rightIntakeServo = null;
    private CRServo windmillServo = null;
    private VoltageSensor batteryVoltageSensor = null;

    // Vision Members (Limelight & AprilTag)
    private Limelight3A limelight = null;
    private AprilTagProcessor aprilTag = null;
    private VisionPortal visionPortal = null;

    // Launcher Constants
    public static final int LAUNCHER_TARGET_VELOCITY = 1260; // 2678 RPM

    // Pedro Pathing Pose Definitions
    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose startdrivetoshootspot = poseFactory.of(34.7624, 10.9925, 240);
    private final Pose startdrivetoshootspotControl1 = poseFactory.of(53.1479, 14.8162, 0);
    private final Pose grabballsonfloor = poseFactory.of(8.6233, 7.1566, -102.5746);
    private final Pose grabballsonfloorControl1 = poseFactory.of(11.6241, 20.6092, 0);
    private final Pose backup = poseFactory.of(8.3207, 26.2561, -89.0921);
    private final Pose goBackForMissedBalls = poseFactory.of(7.6015, 7.0187, -92.2583);
    private final Pose checkHiveTiltStart = poseFactory.of(7.6015, 8.0187, -90);
    private final Pose checkHiveTilt = poseFactory.of(56.6048, 14.0559, -90);
    private final Pose goOtherSide = poseFactory.of(19.3481, 102.3697, -80.7945);
    private final Pose goOtherSideControl1 = poseFactory.of(18.72, 50.64, 0);
    private final Pose lineUpToShootOtherSideStart = poseFactory.of(19.3481, 102.3697, -88);
    private final Pose lineUpToShootOtherSide = poseFactory.of(59.0638, 129, 90);
    private final Pose goToParkStart = poseFactory.of(59.0638, 130.9621, 90);
    private final Pose goToPark = poseFactory.of(9, 120.2887, 0);
    private final Pose goToParkControl1 = poseFactory.of(48.6328, 111.7171, 0);

    /**
     * Builds the Autonomous Ivy Command Structure.
     */
    public Command autoRoutine() {
        Command shootIfTagSeen = conditional(
                this::seesAprilTag,
                sequential(
                        instant(() -> {
                            startLauncher();
                            startTransfer();
                        }),
                        waitMs(2000),
                        instant(this::stopFullShooting)
                ),
                instant(() -> {}) // No-op if no AprilTags seen
        );

        return sequential(
                // 1. Spin up launcher to target speed while driving to shoot spot
                parallel(
                        instant(this::startLauncher),
                        follow(follower, startdrivetoshootspot())
                ),

                // 2. Wait 2 seconds and run transfer/intakeMotor
                instant(() -> {
                    startTransfer();
                    startIntake();
                }),
                waitMs(2000),
                instant(this::stopTransfer),

                // 3. Drive grabballsonfloor path with intake running
                parallel(
                        instant(this::startIntake),
                        follow(follower, grabballsonfloor())
                ),
                waitMs(1000),


                // 4. Continue paths with intake running
                follow(follower, backup()),
                follow(follower, goBackForMissedBalls()),
                waitMs(1000),

                // Stop intake when robot begins checkHiveTilt path
                instant(this::stopIntake),
                instant(this::startLauncher),
                follow(follower, checkHiveTilt()),

                // 5. Wait 1 second at the end of checkHiveTilt pose
                waitMs(1000),

                // If Limelight/AprilTag sees tags, run launcher & transfer for 2 sec
                shootIfTagSeen,
                instant(this::stopFullShooting),

                // 6. Follow remaining paths
                follow(follower, goOtherSide()),
                instant(this::startLauncher),
                follow(follower, lineUpToShootOtherSide()),
                instant(this::startTransfer),
                waitMs(2000),
                instant(this::stopFullShooting),
                follow(follower, goToPark()),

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

        telemetry.addData("Status", "Initialized AutoPath");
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
            launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, new PIDFCoefficients(40, 0, 0, 12.5));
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
                    double compensatedF = 13 * (13.0 / restVoltage);
                    launcher.setPIDFCoefficients(
                            DcMotor.RunMode.RUN_USING_ENCODER,
                            new PIDFCoefficients(40, 0, 0, compensatedF)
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
        if (transferMotor != null) transferMotor.setPower(1.0);
    }

    private void stopTransfer() {
        if (windmillServo != null) windmillServo.setPower(0);
        if (transferMotor != null) transferMotor.setPower(0);
    }

    private void stopFullShooting() {
        stopLauncher();
        stopTransfer();
    }

    // ----------------------------------------------------------------------------------
    // PEDRO PATH DEFINITIONS
    // ----------------------------------------------------------------------------------

    public Path startdrivetoshootspot() {
        return Paths.curve(start, startdrivetoshootspotControl1, startdrivetoshootspot).linear(start, startdrivetoshootspot);
    }

    public Path grabballsonfloor() {
        return Paths.curve(startdrivetoshootspot, grabballsonfloorControl1, grabballsonfloor).tangent();
    }

    public Path backup() {
        return Paths.line(grabballsonfloor, backup).reverseTangent();
    }

    public Path goBackForMissedBalls() {
        return Paths.line(backup, goBackForMissedBalls).tangent();
    }

    public Path checkHiveTilt() {
        return Paths.line(checkHiveTiltStart, checkHiveTilt).linear(checkHiveTiltStart, checkHiveTilt);
    }

    public Path goOtherSide() {
        return Paths.curve(checkHiveTilt, goOtherSideControl1, goOtherSide).reverseTangent();
    }

    public Path lineUpToShootOtherSide() {
        return Paths.line(lineUpToShootOtherSideStart, lineUpToShootOtherSide).linear(lineUpToShootOtherSideStart, lineUpToShootOtherSide);
    }

    public Path goToPark() {
        return Paths.curve(goToParkStart, goToParkControl1, goToPark).linear(goToParkStart, goToPark);
    }
}
