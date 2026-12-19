package org.firstinspires.ftc.teamcode.Auto;

import static com.pedropathing.api.Paths.*;

import com.acmerobotics.dashboard.FtcDashboard;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.pedropathing.paths.interpolator.Interpolator;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.Servo;
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helper.Launcher;
import org.firstinspires.ftc.teamcode.helper.OpModeStorage;
import org.firstinspires.ftc.teamcode.helper.ShooterConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.concurrent.TimeUnit;

@Autonomous(name = "CameraThroughCenterAuto", group = "Autonomous")
public class CameraThroughCenter extends LinearOpMode {

    private static final double DASHBOARD_STREAM_FPS = 15;
    private Follower follower;


    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private String cameraInitError = "OK";
    private boolean exposureApplied = false;
    private String exposureStatus = "WAITING_FOR_STREAM";


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose originalPos = poseFactory.of(9.3,131.5, 0);

    private final Pose start = poseFactory.of(59.2495, 132.2576, 90);
    private final Pose path1 = poseFactory.of(59.5317, 127, 92.4696);
    private final Pose path1Segment1Heading = poseFactory.of(59.5317, 127, 90);
    private final Pose path1Segment2Target = poseFactory.of(61.3, 86, 0);
    private final Pose point2 = poseFactory.of(58.8097, 24.0598, -138.1804);
    private final Pose point2Control1 = poseFactory.of(55.6635, 103.0433, 0);
    private final Pose point2Control2 = poseFactory.of(69.308, 101.6718, 0);
    private final Pose point2Control3 = poseFactory.of(56.7203, 91.1366, 0);
    private final Pose point2Control4 = poseFactory.of(57.8287, 70.2509, 0);
    private final Pose point2Control5 = poseFactory.of(64.9627, 29.565, 0);
    private final Pose point2Segment1Heading = poseFactory.of(58.8097, 24.0598, 90);
    private final Pose point2Segment2Start = poseFactory.of(58.8097, 24.0598, 90);
    private final Pose point2Segment2End = poseFactory.of(58.8097, 24.0598, -90);
    private final Pose point3 = poseFactory.of(14.9129, 8.9293, 180);
    private final Pose point3Control1 = poseFactory.of(45.7234, 8.8752, 0);
    private final Pose point3Segment1Start = poseFactory.of(14.9129, 8.9293, -135);
    private final Pose point3Segment1End = poseFactory.of(14.9129, 8.9293, 180);
    private final Pose point3Segment2Heading = poseFactory.of(14.9129, 8.9293, 180);
    private final Pose point4 = poseFactory.of(10.6628, 8.9713, 180);
    private final Pose point5 = poseFactory.of(21.4558, 114.5948, 151.3385);
    private final Pose point5Control1 = poseFactory.of(16.09, 13.5407, 0);
    private final Pose point5Control2 = poseFactory.of(5.5591, 20.9128, 0);
    private final Pose point5Control3 = poseFactory.of(0, 18.0437, 0);
    private final Pose point5Control4 = poseFactory.of(20.5118, 33.2631, 0);
    private final Pose point5Control5 = poseFactory.of(61.2017, 3.0877, 0);
    private final Pose point5Control6 = poseFactory.of(12.3248, 85.2545, 0);
    private final Pose point5Control7 = poseFactory.of(50.8577, 96.2149, 0);
    private final Pose point5Segment1Start = poseFactory.of(21.4558, 114.5948, 180);
    private final Pose point5Segment1End = poseFactory.of(21.4558, 114.5948, 160);
    private final Pose point5Segment2Start = poseFactory.of(21.4558, 114.5948, 160);
    private final Pose point5Segment2End = poseFactory.of(21.4558, 114.5948, 180);
    private final Pose point5Segment3Heading = poseFactory.of(21.4558, 114.5948, 180);
    private final Pose point5Segment4Start = poseFactory.of(21.4558, 114.5948, 180);
    private final Pose point5Segment4End = poseFactory.of(21.4558, 114.5948, 90);
    private final Pose point5Segment5Heading = poseFactory.of(21.4558, 114.5948, 90);
    private final Pose point5Segment6Heading = poseFactory.of(21.4558, 114.5948, 90);
    private final Pose point5Segment7Start = poseFactory.of(21.4558, 114.5948, 90);
    private final Pose point5Segment7End = poseFactory.of(21.4558, 114.5948, 135);
    private final Pose point5Segment8Target = poseFactory.of(65, 88.06, 0);
    private final Pose point6 = poseFactory.of(20.605, 114.5924, 0);

    private Path path2;
    private Path path3;
    private Path path4;

    private Launcher launcher;
    private DcMotor intake;
    private Servo parkArm;
    private boolean doneWaiting = false;

    // Autonomous routine

    private void waitForTip() {
        while (opModeIsActive()) {
            applyMaxExposureOnceStreamReady();
            if (findAllianceCluster()!=null){
                doneWaiting = true;
                return;
            }
        }
    }
    public Command autoRoutine() {
        Command waitForTip = sequential(
                instant(()->waitForTip())
        );
        return sequential(
                waitForTip,
                instant(()->launcher.spinUp()),
                instant(()->intake.setPower(1.0)),
                follow(follower, path1()),
                launcher.getShootCommand(),
                instant(()->launcher.spinUpCustomVelocity(1250)),
                follow(follower, chainedPath()),
                waitMs(1000),

                follow(follower, path5()),
                waitMs(2000),
                launcher.getShootCommand(),
                follow(follower, path6()),

                instant(()->parkArm.setPosition(1.0)),
                instant(()->intake.setPower(0.0))

        );
    }

    private Prompter prompter;
    private FlowerAuto.Alliance selectedAlliance = FlowerAuto.Alliance.RED;
    private double delay = 0;
    private enum Alliance {
        RED, BLUE
    }
    private boolean isRed = true;
    public void onPromptsComplete() {
        selectedAlliance = prompter.get("alliance");
        isRed = (selectedAlliance == FlowerAuto.Alliance.RED);
        delay = prompter.get("delay");


        //telemetry.addData("Selected Alliance", team);
        telemetry.addData("Selected Delay", delay);
        telemetry.update();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setDirection(DcMotorSimple.Direction.REVERSE);
        parkArm = hardwareMap.get(Servo.class, "parkArm");
        launcher = new Launcher(hardwareMap);
        follower.setPose(originalPos);
        follower.update();

        parkArm.setPosition(0.0);

        prompter = new Prompter(this);
        prompter.prompt("alliance", new OptionPrompt<>("Select Alliance", FlowerAuto.Alliance.RED, FlowerAuto.Alliance.BLUE))
                .prompt("delay", new ValuePrompt<>("Start Delay", Double.class, 0.0, 30.0, 0.0, 1.0))
                .showSummary()
                .onComplete(this::onPromptsComplete);

        while (!isStarted() && !isStopRequested()) {
            prompter.run();
            follower.update();
        }
        initAprilTag();
        initDashboardStream();
        waitForStart();
        applyMaxExposureOnceStreamReady();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            applyMaxExposureOnceStreamReady();
            follower.update();

            AprilTagClusterDetection desiredCluster = findAllianceCluster();
            boolean hiveIsRight = follower.pose().y() <= 70;
            double targetX;
            double targetY;
            if (hiveIsRight) {
                targetX = 58;
                targetY = 52;
            } else {
                targetX = 58;
                targetY = 90;
            }

            double distanceToTarget = Math.max(1e-3, Math.hypot(targetX - follower.pose().x(), targetY - follower.pose().y()));

            if(launcher.getCurrentState()==Launcher.ShootState.IDLE && doneWaiting) {
                if (desiredCluster != null && desiredCluster.ftcPose != null) {
                    double x = desiredCluster.ftcPose.range;
                    double calculatedVelocity = (ShooterConstants.Carry / (1.0 + Math.exp(-(ShooterConstants.K * x + ShooterConstants.L)))) + 10+ShooterConstants.regressionOffset;
                    //launcher.spinUpCustomVelocity(calculatedVelocity);
                } else {
                    double x = distanceToTarget;
                    double calculatedVelocity = (ShooterConstants.x3 * x * x * x + ShooterConstants.x2 * x * x + ShooterConstants.x1 * x + ShooterConstants.x0+10);
                    //launcher.spinUpCustomVelocity(calculatedVelocity);
                }
            }

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }
            telemetry.addData("Exposure: ", exposureStatus);

            telemetry.update();
            Scheduler.execute();
            if(opModeIsActive()){OpModeStorage.autonomousEndPose = follower.pose();}

            OpModeStorage.isRedAlliance = (selectedAlliance == FlowerAuto.Alliance.RED);

        }
        stopDashboardStream();
        if (visionPortal != null) {
            visionPortal.close();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).heading(Interpolator.piecewise().until(0.0997, Interpolator.constant(path1Segment1Heading)).until(1, Interpolator.facingPoint(path1Segment2Target).reverse()));
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2Control3, point2Control4, point2Control5, point2).heading(Interpolator.piecewise().until(0.0468, Interpolator.constant(point2Segment1Heading)).until(0.0911, Interpolator.linear(point2Segment2Start, point2Segment2End).reverse()).until(1, Interpolator.tangent));
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.5, Interpolator.linear(point3Segment1Start, point3Segment1End)).until(1, Interpolator.constant(point3Segment2Heading)));
    }

    public Path path4() {
        return Paths.line(point3, point4).constant(point4);
    }

    public Path path5() {
        return Paths.curve(point4, point5Control1, point5Control2, point5Control3, point5Control4, point5Control5, point5Control6, point5Control7, point5).heading(Interpolator.piecewise().until(0.0256, Interpolator.linear(point5Segment1Start, point5Segment1End)).until(0.0523, Interpolator.linear(point5Segment2Start, point5Segment2End)).until(0.152, Interpolator.constant(point5Segment3Heading)).until(0.323, Interpolator.linear(point5Segment4Start, point5Segment4End)).until(0.5621, Interpolator.constant(point5Segment5Heading)).until(0.782, Interpolator.constant(point5Segment6Heading)).until(0.8723, Interpolator.linear(point5Segment7Start, point5Segment7End)).until(1, Interpolator.facingPoint(point5Segment8Target).reverse()));
    }

    public Path path6() {
        return Paths.line(point5, point6).constant(point6);
    }
    private Path chainedPath(){
        return Paths.path(path2(), path3().with(Constants.foresightConfig.maxPathSpeed.at(0.7)),path4());
    }


    private void applyMaxExposureOnceStreamReady() {
        if (/*exposureApplied || */visionPortal == null) {
            return;
        }
        if (visionPortal.getCameraState() != VisionPortal.CameraState.STREAMING) {
            exposureStatus = "WAITING (" + visionPortal.getCameraState() + ")";
            return;
        }
        try {
            ExposureControl exposureControl = visionPortal.getCameraControl(ExposureControl.class);
            if (exposureControl == null) {
                exposureStatus = "WAITING_FOR_CONTROL";
                return;
            }
            if (exposureControl.getMode() != ExposureControl.Mode.Manual) {
                exposureControl.setMode(ExposureControl.Mode.Manual);
            }

            long maxExposureMs = (long)ShooterConstants.exposureModifier;
            if (maxExposureMs < 1) {
                maxExposureMs = 1;
            }

            boolean applied = exposureControl.setExposure(maxExposureMs, TimeUnit.MILLISECONDS);
            if (applied) {
                exposureStatus = "APPLIED: " + maxExposureMs + " ms";
                exposureApplied = true;
            } else {
                exposureStatus = "RETRYING (" + maxExposureMs + " ms)";
            }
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
}
