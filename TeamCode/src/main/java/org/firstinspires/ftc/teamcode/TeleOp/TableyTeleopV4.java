/*package org.firstinspires.ftc.teamcode.TeleOp;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.skeletonarmy.marrow.telemetry.FormatBuilder;
import com.skeletonarmy.marrow.telemetry.HtmlColor;
import com.skeletonarmy.marrow.telemetry.MarrowTelemetry;
import com.skeletonarmy.marrow.telemetry.modifiers.BoldModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.ColorModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.EmptyModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.HtmlTextSize;
import com.skeletonarmy.marrow.telemetry.modifiers.SizeModifier;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helper.Launcher;
import org.firstinspires.ftc.teamcode.helper.OpModeStorage;
import org.firstinspires.ftc.teamcode.helper.RobotRenderer;
import org.firstinspires.ftc.teamcode.helper.ShooterConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

@TeleOp(name = "Tabley TeleOp V4")
public class TableyTeleopV4 extends LinearOpMode {
    private static double CAMERA_LATERAL_OFFSET_IN = ShooterConstants.cameraOffset;
    private static double LAUNCHER_LATERAL_OFFSET_IN = ShooterConstants.offset;

    private Launcher launcher;
    private Follower follower;
    private LED LEDred;
    private LED LEDgreen;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Original waypoints
    private final Pose waypoint1 = poseFactory.of(56.14, 11.77, 270);
    private final Pose waypoint2 = poseFactory.of(61.9166, 131.2101, 90);

    // Shooting waypoints (waypoint3 and its counterpart flipped across y = 72)
    private final Pose waypoint3 = poseFactory.of(14.1948, 116.8291, 0);
    private final Pose waypoint4 = poseFactory.of(14.1948, 27.1709, 0);

    // Quadrant Flower Coordinates
    private final Pose flowerQ1 = poseFactory.of(140.31, 94.97, 0);
    private final Pose flowerQ2 = poseFactory.of(47.09, 139.74, 0);
    private final Pose flowerQ3 = poseFactory.of(1.34, 46.86, 0);
    private final Pose flowerQ4 = poseFactory.of(94.78, 1.62, 0);

    private boolean lastRightBumper = false;

    private boolean hiveIsRight = true;
    private boolean isOriented = false;
    private double targetX;
    private double targetY;
    private PIDController headingPID = new PIDController(ShooterConstants.headingP, 0.0, 0.0);

    private double offset = ShooterConstants.offset;
    private boolean isRed;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MarrowTelemetry(telemetry);
        launcher = new Launcher(hardwareMap);
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo flowerArm0 = hardwareMap.get(Servo.class, "flowerArm0");
        Servo flowerArm1 = hardwareMap.get(Servo.class, "flowerArm1");
        Servo parkArm = hardwareMap.get(Servo.class, "parkArm");
        isRed = OpModeStorage.isRedAlliance;

        Servo releaseP = hardwareMap.get(Servo.class, "releaseP");
        LEDred = hardwareMap.get(LED.class, "LEDred");
        LEDgreen = hardwareMap.get(LED.class, "LEDgreen");

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);
        follower.update();

        initAprilTag();
        LEDred.off();
        LEDgreen.off();

        waitForStart();
        resetRuntime();
        launcher.spinUp();
        follower.update();
        parkArm.setPosition(0.0);
        double lastHeadingP = ShooterConstants.headingP;

        while (opModeIsActive()) {
            boolean currentRightBumper = gamepad1.right_bumper;

            isRed = OpModeStorage.isRedAlliance;
            CAMERA_LATERAL_OFFSET_IN = ShooterConstants.cameraOffset;
            LAUNCHER_LATERAL_OFFSET_IN = ShooterConstants.offset;
            offset = ShooterConstants.offset;

            Pose robotPose = follower.pose();

            AprilTagClusterDetection desiredCluster = findAllianceCluster();

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    robotPose.heading()
            );

            hiveIsRight = robotPose.y() <= 70;
            if (hiveIsRight) {
                targetX = 58;
                targetY = 52;
            } else {
                targetX = 58;
                targetY = 90;
            }

            // --- Velocity Shooting (AprilTag Range When Visible, Default When Not) ---
            if (desiredCluster != null && desiredCluster.ftcPose != null) {
                double x = desiredCluster.ftcPose.range;
                double calculatedVelocity = (1318.1555 / (1.0 + Math.exp(-(0.0144588 * x + 1.9079)))) + ShooterConstants.regressionOffset;
                launcher.spinUpCustomVelocity(calculatedVelocity);
            } else {
                launcher.spinUpCustomVelocity(ShooterConstants.launchP);
            }

            boolean triggerShoot = (currentRightBumper && !lastRightBumper);
            launcher.update(triggerShoot);

            // --- Y BUTTON TOGGLE (AUTO-ALIGN MODE) ---
            if (gamepad1.yWasPressed()) {
                isOriented = !isOriented;
            }

            // --- FEATURE 3: Quadrant-Based Flower Navigation & Intake (X Button) ---
            boolean flowerIntakeActive = false;
            if (gamepad1.xWasPressed()) {
                Pose targetFlower;
                if (robotPose.x() > 72 && robotPose.y() > 72) {
                    targetFlower = flowerQ1;
                } else if (robotPose.x() <= 72 && robotPose.y() > 72) {
                    targetFlower = flowerQ2;
                } else if (robotPose.x() <= 72 && robotPose.y() <= 72) {
                    targetFlower = flowerQ3;
                } else {
                    targetFlower = flowerQ4;
                }

                follower.follow(Paths.line(robotPose, targetFlower).linear(robotPose, targetFlower));
                flowerArm0.setPosition(0.0);
                flowerArm1.setPosition(1.0);
                flowerIntakeActive = true;
            }

            // --- D-PAD UP: Original Hive Navigation ---
            if (gamepad1.dpadUpWasPressed()) {
                if (robotPose.y() > 70) {
                    follower.follow(Paths.line(robotPose, waypoint2).linear(robotPose, waypoint2));
                } else {
                    follower.follow(Paths.line(robotPose, waypoint1).linear(robotPose, waypoint1));
                }
            }

            // --- FEATURE 1: D-PAD RIGHT: New Shooting Position Navigation ---
            if (gamepad1.dpadRightWasPressed()) {
                if (robotPose.y() > 72) {
                    follower.follow(Paths.line(robotPose, waypoint3).linear(robotPose, waypoint3));
                } else {
                    follower.follow(Paths.line(robotPose, waypoint4).linear(robotPose, waypoint4));
                }
            }

            // --- AUTO-ALIGN: APRILTAG WHEN VISIBLE, OLD COORDINATE SYSTEM WHEN NOT ---
            if (isOriented) {
                double arctanOrientation;

                if (desiredCluster != null && desiredCluster.ftcPose != null) {
                    double range = Math.max(1e-3, desiredCluster.ftcPose.range);
                    double bearingRad = Math.toRadians(desiredCluster.ftcPose.bearing);

                    double xCam = range * Math.cos(bearingRad);
                    double yCam = range * Math.sin(bearingRad);
                    double yLaunch = yCam + (LAUNCHER_LATERAL_OFFSET_IN - CAMERA_LATERAL_OFFSET_IN);

                    double launcherAngleToTag = Math.atan2(yLaunch, xCam);
                    arctanOrientation = robotPose.heading() + launcherAngleToTag;
                } else {
                    double currentX = robotPose.x();
                    double currentY = robotPose.y();

                    double distanceToTarget = Math.max(1e-3, Math.hypot(targetX - currentX, targetY - currentY));
                    double baseAngle = Math.atan2(targetY - currentY, targetX - currentX);
                    double dynamicOffset = Math.atan2(offset, distanceToTarget);

                    arctanOrientation = baseAngle + Math.PI + dynamicOffset;

                    if (ShooterConstants.headingP != lastHeadingP) {
                        headingPID = new PIDController(ShooterConstants.headingP, 0.0, 0.0);
                        lastHeadingP = ShooterConstants.headingP;
                    }
                }

                powers = ManualDrive.headingLock(follower, headingPID, powers, arctanOrientation);
            }

            boolean driverMovingSticks = Math.abs(gamepad1.left_stick_x) > 0.1
                    || Math.abs(gamepad1.left_stick_y) > 0.1
                    || Math.abs(gamepad1.right_stick_x) > 0.1;

            if (!follower.isBusy() || driverMovingSticks) {
                ManualDrive.driveOrHold(follower, powers);
            }
            follower.update();

            robotPose = follower.pose();
            lastRightBumper = currentRightBumper;

            if (gamepad1.a) {
                follower.setPose(poseFactory.of(9.3, 131.5, 0));
            }
            if (gamepad1.dpad_left) {
                flowerArm0.setPosition(0.0);
                flowerArm1.setPosition(1.0);
            }

            if (launcher.getCurrentState() != Launcher.ShootState.RUN_RELEASE && gamepad1.left_bumper) {
                Launcher.servoOverride = true;
                releaseP.setPosition(0.0);
            } else {
                Launcher.servoOverride = false;
            }

            if (flowerIntakeActive) {
                intake.setPower(1.0);
            } else {
                intake.setPower(gamepad1.left_trigger_pressed ? -1.0 : gamepad1.right_trigger);
            }

            telemetry.addData("Shoot State", String.valueOf(launcher.getCurrentState()), new BoldModifier());
            telemetry.addData("Flywheel P Velocity", launcher.getFlywheelPVelocity());
            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
            telemetry.addData("Align Source",
                    (desiredCluster != null && desiredCluster.ftcPose != null) ? "AprilTag" : "Old Coords");
            telemetry.addData("Cluster Target",
                    (desiredCluster != null && desiredCluster.metadata != null)
                            ? desiredCluster.metadata.name
                            : "None");
            if (desiredCluster != null && desiredCluster.ftcPose != null) {
                telemetry.addData("Cluster range", desiredCluster.ftcPose.range);
            }
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            new FormatBuilder(isOriented())
                    .addConditional(this::isOriented, new ColorModifier(HtmlColor.LIME_GREEN), new ColorModifier(HtmlColor.RED))
                    .italic()
                    .printData(telemetry, "Is Oriented (Auto-Align)");
            new FormatBuilder(timeLeft())
                    .addConditional(this::last10Seconds, new ColorModifier(HtmlColor.RED), new ColorModifier(HtmlColor.LIME_GREEN))
                    .bold()
                    .addConditional(this::last10Seconds, new SizeModifier(HtmlTextSize.BIG), new EmptyModifier())
                    .printData(telemetry, "Time Remaining");

            RobotRenderer.drawRobot(follower);
            telemetry.update();

            if (desiredCluster != null && desiredCluster.ftcPose != null) {
                if (isOriented) {
                    LEDred.off();
                    LEDgreen.on();
                } else {
                    LEDred.on();
                    LEDgreen.off();
                }
            } else if (isOriented) {
                LEDgreen.on();
                LEDred.on();
            } else {
                LEDred.off();
                LEDgreen.off();
            }
        }

        if (visionPortal != null) {
            visionPortal.close();
        }
        launcher.stop();
        LEDred.off();
        LEDgreen.off();
    }

    private void initAprilTag() {
        try {
            aprilTagProcessor = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTagProcessor)
                    .enableLiveView(true)
                    .setAutoStartStreamOnBuild(true)
                    .build();
        } catch (Throwable t) {
            aprilTagProcessor = null;
            visionPortal = null;
        }
    }

    private AprilTagClusterDetection findAllianceCluster() {
        if (aprilTagProcessor == null) {
            return null;
        }
        try {
            String requiredAlliance = isRed ? "RED" : "BLUE";
            for (AprilTagDetection detection : aprilTagProcessor.getDetections()) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null
                            && clusterDet.metadata.name != null
                            && clusterDet.ftcPose != null
                            && clusterDet.metadata.name.toUpperCase().contains(requiredAlliance)
                            && Math.abs(clusterDet.ftcPose.roll) < 90.0) {
                        return clusterDet;
                    }
                }
            }
        } catch (Throwable ignored) {
        }
        return null;
    }

    private int timeLeft() {
        return (int) (120 - getRuntime());
    }

    private boolean last10Seconds() {
        return timeLeft() <= 10;
    }

    private boolean isOriented() {
        return isOriented;
    }
}

 */
package org.firstinspires.ftc.teamcode.TeleOp;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.controllers.PIDController;
import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.follower.Follower;
import com.pedropathing.follower.ManualDrive;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.LED;
import com.qualcomm.robotcore.hardware.Servo;
import com.skeletonarmy.marrow.telemetry.FormatBuilder;
import com.skeletonarmy.marrow.telemetry.HtmlColor;
import com.skeletonarmy.marrow.telemetry.MarrowTelemetry;
import com.skeletonarmy.marrow.telemetry.modifiers.BoldModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.ColorModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.EmptyModifier;
import com.skeletonarmy.marrow.telemetry.modifiers.HtmlTextSize;
import com.skeletonarmy.marrow.telemetry.modifiers.SizeModifier;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helper.Launcher;
import org.firstinspires.ftc.teamcode.helper.OpModeStorage;
import org.firstinspires.ftc.teamcode.helper.RobotRenderer;
import org.firstinspires.ftc.teamcode.helper.ShooterConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.concurrent.TimeUnit;

@TeleOp(name = "Tabley TeleOp V4")
public class TableyTeleopV4 extends LinearOpMode {
    private static final double DASHBOARD_STREAM_FPS = 15.0;

    private static double CAMERA_LATERAL_OFFSET_IN = ShooterConstants.cameraOffset;
    private static double LAUNCHER_LATERAL_OFFSET_IN = ShooterConstants.offset;

    private Launcher launcher;
    private Follower follower;
    private LED LEDred;
    private LED LEDgreen;

    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private String cameraInitError = "OK";
    private boolean exposureApplied = false;
    private String exposureStatus = "WAITING_FOR_STREAM";

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Original waypoints
    private final Pose waypoint1 = poseFactory.of(56.14, 11.77, 270);
    private final Pose waypoint2 = poseFactory.of(61.9166, 131.2101, 90);

    // Shooting waypoints (waypoint3 and its counterpart flipped across y = 72)
    private final Pose waypoint3 = poseFactory.of(14.1948, 116.8291, 0);
    private final Pose waypoint4 = poseFactory.of(14.1948, 27.1709, 0);

    // Quadrant Flower Coordinates
    private final Pose flowerQ1 = poseFactory.of(140.31, 94.97, 0);
    private final Pose flowerQ2 = poseFactory.of(47.09, 139.74, 0);
    private final Pose flowerQ3 = poseFactory.of(1.34, 46.86, 0);
    private final Pose flowerQ4 = poseFactory.of(94.78, 1.62, 0);

    private boolean lastRightBumper = false;

    private boolean hiveIsRight = true;
    private boolean isOriented = false;
    private double targetX;
    private double targetY;
    private PIDController headingPID = new PIDController(ShooterConstants.headingP, 0.0, 0.0);

    private double offset = ShooterConstants.offset;
    private double distanceToTarget;
    private boolean isRed;

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MarrowTelemetry(telemetry);
        launcher = new Launcher(hardwareMap);
        DcMotor intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        Servo flowerArm0 = hardwareMap.get(Servo.class, "flowerArm0");
        Servo flowerArm1 = hardwareMap.get(Servo.class, "flowerArm1");
        Servo parkArm = hardwareMap.get(Servo.class, "parkArm");
        isRed = OpModeStorage.isRedAlliance;

        Servo releaseP = hardwareMap.get(Servo.class, "releaseP");
        LEDred = hardwareMap.get(LED.class, "LEDred");
        LEDgreen = hardwareMap.get(LED.class, "LEDgreen");

        follower = Constants.create(hardwareMap);
        follower.setPose(OpModeStorage.autonomousEndPose);
        //follower.update();

        initAprilTag();
        initDashboardStream();
        LEDred.off();
        LEDgreen.off();

        waitForStart();
        resetRuntime();
        launcher.spinUp();
        follower.update();
        parkArm.setPosition(0.0);
        double lastHeadingP = ShooterConstants.headingP;
        follower.setPose(OpModeStorage.autonomousEndPose);

        while (opModeIsActive()) {
            applyMaxExposureOnceStreamReady();

            boolean currentRightBumper = gamepad1.right_bumper;

            isRed = OpModeStorage.isRedAlliance;
            CAMERA_LATERAL_OFFSET_IN = ShooterConstants.cameraOffset;
            LAUNCHER_LATERAL_OFFSET_IN = ShooterConstants.offset;
            offset = ShooterConstants.offset;

            Pose robotPose = follower.pose();

            AprilTagClusterDetection desiredCluster = findAllianceCluster();

            DrivePowers powers = ManualDrive.fieldCentric(
                    -gamepad1.left_stick_y,
                    -gamepad1.left_stick_x,
                    -gamepad1.right_stick_x,
                    robotPose.heading()
            );

            hiveIsRight = robotPose.y() <= 70;
            if (hiveIsRight) {
                targetX = 58;
                targetY = 52;
            } else {
                targetX = 58;
                targetY = 90;
            }

            // --- Velocity Shooting (AprilTag Range When Visible, Default When Not) ---
            if(launcher.getCurrentState()!=Launcher.ShootState.IDLE) {
                if (desiredCluster != null && desiredCluster.ftcPose != null) {
                    double x = desiredCluster.ftcPose.range;
                    double calculatedVelocity = (ShooterConstants.Carry / (1.0 + Math.exp(-(ShooterConstants.K * x + ShooterConstants.L)))) + ShooterConstants.regressionOffset;
                    launcher.spinUpCustomVelocity(calculatedVelocity);
                } else {
                    double x = distanceToTarget;
                    double calculatedVelocity = (ShooterConstants.x3 * x * x * x + ShooterConstants.x2 * x * x + ShooterConstants.x1 * x + ShooterConstants.x0);
                    launcher.spinUpCustomVelocity(calculatedVelocity);
                }
            }

            boolean triggerShoot = (currentRightBumper && !lastRightBumper);
            launcher.update(triggerShoot);

            // --- Y BUTTON TOGGLE (AUTO-ALIGN MODE) ---
            if (gamepad1.yWasPressed()) {
                isOriented = !isOriented;
            }

            // --- FEATURE 3: Quadrant-Based Flower Navigation & Intake (X Button) ---
            boolean flowerIntakeActive = false;
            if (gamepad1.xWasPressed()) {
                Pose targetFlower;
                if (robotPose.x() > 72 && robotPose.y() > 72) {
                    targetFlower = flowerQ1;
                } else if (robotPose.x() <= 72 && robotPose.y() > 72) {
                    targetFlower = flowerQ2;
                } else if (robotPose.x() <= 72 && robotPose.y() <= 72) {
                    targetFlower = flowerQ3;
                } else {
                    targetFlower = flowerQ4;
                }

                follower.follow(Paths.line(robotPose, targetFlower).linear(robotPose, targetFlower));
                flowerArm0.setPosition(0.0);
                flowerArm1.setPosition(1.0);
                flowerIntakeActive = true;
            }

            // --- D-PAD UP: Original Hive Navigation ---
            if (gamepad1.dpadUpWasPressed()) {
                if (robotPose.y() > 70) {
                    follower.follow(Paths.line(robotPose, waypoint2).linear(robotPose, waypoint2));
                } else {
                    follower.follow(Paths.line(robotPose, waypoint1).linear(robotPose, waypoint1));
                }
            }

            // --- FEATURE 1: D-PAD RIGHT: New Shooting Position Navigation ---
            if (gamepad1.dpadRightWasPressed()) {
                if (robotPose.y() > 72) {
                    follower.follow(Paths.line(robotPose, waypoint3).linear(robotPose, waypoint3));
                } else {
                    follower.follow(Paths.line(robotPose, waypoint4).linear(robotPose, waypoint4));
                }
            }

            // --- AUTO-ALIGN: APRILTAG WHEN VISIBLE, OLD COORDINATE SYSTEM WHEN NOT ---

                double arctanOrientation;

                if (desiredCluster != null && desiredCluster.ftcPose != null) {
                    double range = Math.max(1e-3, desiredCluster.ftcPose.range);
                    double bearingRad = Math.toRadians(desiredCluster.ftcPose.bearing);

                    double xCam = range * Math.cos(bearingRad);
                    double yCam = range * Math.sin(bearingRad);
                    double yLaunch = yCam + (LAUNCHER_LATERAL_OFFSET_IN - CAMERA_LATERAL_OFFSET_IN);

                    double launcherAngleToTag = Math.atan2(yLaunch, xCam);
                    arctanOrientation = robotPose.heading() + launcherAngleToTag;
                } else {
                    double currentX = robotPose.x();
                    double currentY = robotPose.y();

                    distanceToTarget = Math.max(1e-3, Math.hypot(targetX - currentX, targetY - currentY));
                    double baseAngle = Math.atan2(targetY - currentY, targetX - currentX);
                    double dynamicOffset = Math.atan2(offset, distanceToTarget);

                    arctanOrientation = baseAngle + Math.PI + dynamicOffset;

                    if (ShooterConstants.headingP != lastHeadingP) {
                        headingPID = new PIDController(ShooterConstants.headingP, 0.0, 0.0);
                        lastHeadingP = ShooterConstants.headingP;
                    }
                }
            if (isOriented) {
                powers = ManualDrive.headingLock(follower, headingPID, powers, arctanOrientation);
            }

            boolean driverMovingSticks = Math.abs(gamepad1.left_stick_x) > 0.1
                    || Math.abs(gamepad1.left_stick_y) > 0.1
                    || Math.abs(gamepad1.right_stick_x) > 0.1;

            if (launcher.getCurrentState() == Launcher.ShootState.IDLE && (!follower.isBusy() || driverMovingSticks)) {
                //ManualDrive.driveOrHold(follower, powers);
                follower.manual(powers);
            }
            follower.update();

            robotPose = follower.pose();
            lastRightBumper = currentRightBumper;

            if (gamepad1.a) {
                follower.setPose(poseFactory.of(9.3, 131.5, 0));
            }
            if (gamepad1.dpad_left) {
                flowerArm0.setPosition(0.0);
                flowerArm1.setPosition(1.0);
            }

            if (launcher.getCurrentState() != Launcher.ShootState.RUN_RELEASE && gamepad1.left_bumper) {
                Launcher.servoOverride = true;
                releaseP.setPosition(0.0);
            } else {
                Launcher.servoOverride = false;
            }

            if (flowerIntakeActive) {
                intake.setPower(1.0);
            } else {
                intake.setPower(gamepad1.left_trigger_pressed ? -1.0 : gamepad1.right_trigger);
            }

            telemetry.addData("Camera Init", cameraInitError);
            telemetry.addData("Camera State", visionPortal != null ? visionPortal.getCameraState() : "NULL");
            telemetry.addData("Exposure", exposureStatus);
            telemetry.addData("Shoot State", String.valueOf(launcher.getCurrentState()), new BoldModifier());
            telemetry.addData("Flywheel P Velocity", launcher.getFlywheelPVelocity());
            telemetry.addData("Alliance", isRed ? "RED" : "BLUE");
            telemetry.addData("Align Source",
                    (desiredCluster != null && desiredCluster.ftcPose != null) ? "AprilTag" : "Old Coords");
            telemetry.addData("Cluster Target",
                    (desiredCluster != null && desiredCluster.metadata != null)
                            ? desiredCluster.metadata.name
                            : "None");
            if (desiredCluster != null && desiredCluster.ftcPose != null) {
                telemetry.addData("Cluster range", desiredCluster.ftcPose.range);
            }
            telemetry.addData("Robot X", robotPose.x());
            telemetry.addData("Robot Y", robotPose.y());
            telemetry.addData("Robot Heading", Math.toDegrees(robotPose.heading()));
            telemetry.addData("Distance to Target (pos based): ", distanceToTarget);
            new FormatBuilder(isOriented())
                    .addConditional(this::isOriented, new ColorModifier(HtmlColor.LIME_GREEN), new ColorModifier(HtmlColor.RED))
                    .italic()
                    .printData(telemetry, "Is Oriented (Auto-Align)");
            new FormatBuilder(timeLeft())
                    .addConditional(this::last10Seconds, new ColorModifier(HtmlColor.RED), new ColorModifier(HtmlColor.LIME_GREEN))
                    .bold()
                    .addConditional(this::last10Seconds, new SizeModifier(HtmlTextSize.BIG), new EmptyModifier())
                    .printData(telemetry, "Time Remaining");

            RobotRenderer.drawRobot(follower);
            telemetry.update();

            if (desiredCluster != null && desiredCluster.ftcPose != null) {
                if (isOriented) {
                    LEDred.off();
                    LEDgreen.on();
                } else {
                    LEDred.on();
                    LEDgreen.off();
                }
            } else if (isOriented) {
                LEDgreen.on();
                LEDred.on();
            } else {
                LEDred.off();
                LEDgreen.off();
            }
        }

        stopDashboardStream();
        if (visionPortal != null) {
            visionPortal.close();
        }
        launcher.stop();
        LEDred.off();
        LEDgreen.off();
    }

    private void applyMaxExposureOnceStreamReady() {
        if (exposureApplied || visionPortal == null) {
            return;
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            exposureStatus = "WAITING (" + visionPortal.getCameraState() + ")";
            return;
        }
        try {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl == null) {
                exposureStatus = "UNSUPPORTED";
                exposureApplied = true;
                return;
            }
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
            }
            long maxExposureMs = (long)(exposureControl.getMaxExposure(TimeUnit.MILLISECONDS)*ShooterConstants.exposureModifier);
            boolean applied = exposureControl.setExposure(maxExposureMs, TimeUnit.MILLISECONDS);
            exposureStatus = (applied ? "MAX: " : "FAILED MAX: ") + maxExposureMs + " ms";
            exposureApplied = true;
        } catch (Throwable t) {
            exposureStatus = "ERR: " + t.getClass().getSimpleName() + ": " + t.getMessage();
        }
    }

    private void initAprilTag() {
        try {
            cameraInitError = "OK";
            exposureApplied = false;
            exposureStatus = "WAITING_FOR_STREAM";
            aprilTagProcessor = new AprilTagProcessor.Builder()
                    .setTagLibrary(AprilTagGameDatabase.getCurrentGameTagLibrary())
                    .setOutputUnits(DistanceUnit.INCH, AngleUnit.DEGREES)
                    .build();
            visionPortal = new VisionPortal.Builder()
                    .setCamera(hardwareMap.get(WebcamName.class, "Webcam 1"))
                    .addProcessor(aprilTagProcessor)
                    .enableLiveView(true)
                    .setAutoStartStreamOnBuild(true)
                    .build();
            visionPortal.resumeLiveView();
        } catch (Throwable t) {
            aprilTagProcessor = null;
            visionPortal = null;
            cameraInitError = t.getClass().getSimpleName() + ": " + t.getMessage();
        }
    }

    private void initDashboardStream() {
        if (visionPortal == null) {
            return;
        }
        try {
            FtcDashboard dashboard = FtcDashboard.getInstance();
            if (dashboard != null) {
                dashboard.startCameraStream(visionPortal, DASHBOARD_STREAM_FPS);
            }
        } catch (Throwable ignored) {
        }
    }

    private void stopDashboardStream() {
        try {
            FtcDashboard dashboard = FtcDashboard.getInstance();
            if (dashboard != null) {
                dashboard.stopCameraStream();
            }
        } catch (Throwable ignored) {
        }
    }

    private AprilTagClusterDetection findAllianceCluster() {
        if (aprilTagProcessor == null) {
            return null;
        }
        try {
            String requiredAlliance = isRed ? "RED" : "BLUE";
            for (AprilTagDetection detection : aprilTagProcessor.getDetections()) {
                if (detection instanceof AprilTagClusterDetection) {
                    AprilTagClusterDetection clusterDet = (AprilTagClusterDetection) detection;
                    if (clusterDet.metadata != null
                            && clusterDet.metadata.name != null
                            && clusterDet.ftcPose != null
                            && clusterDet.metadata.name.toUpperCase().contains(requiredAlliance)
                            && Math.abs(clusterDet.ftcPose.roll) < 90.0) {
                        return clusterDet;
                    }
                }
            }
        } catch (Throwable ignored) {
        }
        return null;
    }

    private int timeLeft() {
        return (int) (120 - getRuntime());
    }

    private boolean last10Seconds() {
        return timeLeft() <= 10;
    }

    private boolean isOriented() {
        return isOriented;
    }
}