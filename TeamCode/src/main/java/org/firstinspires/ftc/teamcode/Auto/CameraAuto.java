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
import com.skeletonarmy.marrow.prompts.OptionPrompt;
import com.skeletonarmy.marrow.prompts.Prompter;
import com.skeletonarmy.marrow.prompts.ValuePrompt;

import org.firstinspires.ftc.robotcore.external.hardware.camera.WebcamName;
import org.firstinspires.ftc.robotcore.external.hardware.camera.controls.ExposureControl;
import org.firstinspires.ftc.robotcore.external.navigation.AngleUnit;
import org.firstinspires.ftc.robotcore.external.navigation.DistanceUnit;
import org.firstinspires.ftc.teamcode.helper.Launcher;
import org.firstinspires.ftc.teamcode.helper.ShooterConstants;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.vision.VisionPortal;
import org.firstinspires.ftc.vision.apriltag.AprilTagClusterDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagDetection;
import org.firstinspires.ftc.vision.apriltag.AprilTagGameDatabase;
import org.firstinspires.ftc.vision.apriltag.AprilTagProcessor;

import java.util.concurrent.TimeUnit;

@Autonomous(name = "CameraAuto", group = "Autonomous")
public class CameraAuto extends LinearOpMode {

    private static final double DASHBOARD_STREAM_FPS = 15;
    private Follower follower;


    private VisionPortal visionPortal;
    private AprilTagProcessor aprilTagProcessor;
    private String cameraInitError = "OK";
    private boolean exposureApplied = false;
    private String exposureStatus = "WAITING_FOR_STREAM";


    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.2495, 133.1052, 90);
    private final Pose path1 = poseFactory.of(59.5598, 124.5017, 92.588);
    private final Pose path1Segment1Heading = poseFactory.of(59.5598, 124.5017, 90);
    private final Pose path1Segment2Target = poseFactory.of(61.3, 86, 0);
    private final Pose point2 = poseFactory.of(8.3724, 9.316, -177.5532);
    private final Pose point2Control1 = poseFactory.of(59.7489, 93.2895, 0);
    private final Pose point2Control2 = poseFactory.of(0, 123.8779, 0);
    private final Pose point2Control3 = poseFactory.of(25.4723, 101.9009, 0);
    private final Pose point2Control4 = poseFactory.of(15.1434, 69.8486, 0);
    private final Pose point2Control5 = poseFactory.of(9.7984, 47.389, 0);
    private final Pose point2Control6 = poseFactory.of(41.8999, 9.2322, 0);
    private final Pose point2Control7 = poseFactory.of(67.9526, 9.2866, 0);
    private final Pose point2Control8 = poseFactory.of(24.6981, 10.0136, 0);
    private final Pose point2Segment2Start = poseFactory.of(8.3724, 9.316, 109.5839);
    private final Pose point2Segment2End = poseFactory.of(8.3724, 9.316, 180);
    private final Pose point3 = poseFactory.of(20.6755, 114.7761, 147.7413);
    private final Pose point3Control1 = poseFactory.of(37.1881, 8.1759, 0);
    private final Pose point3Segment1Heading = poseFactory.of(20.6755, 114.7761, 180);
    private final Pose point3Segment2Start = poseFactory.of(20.6755, 114.7761, 180);
    private final Pose point3Segment2End = poseFactory.of(20.6755, 114.7761, 90);
    private final Pose point3Segment4Start = poseFactory.of(20.6755, 114.7761, 97.513);
    private final Pose point3Segment4End = poseFactory.of(20.6755, 114.7761, 150);
    private final Pose point3Segment5Target = poseFactory.of(65, 86.8, 0);
    private final Pose point4 = poseFactory.of(20.3655, 114.773, 0.5571);

    private Launcher launcher;

    // Autonomous routine

    private void waitForTip() {
        while (opModeIsActive()) {
            if (findAllianceCluster()!=null){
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
                follow(follower, path1()),
                launcher.getShootCommand(),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4())
        );
    }

    private Prompter prompter;
    private Alliance selectedAlliance = Alliance.RED;
    private double delay = 0;
    private enum Alliance {
        RED, BLUE
    }
    private boolean isRed = true;
    public void onPromptsComplete() {
        selectedAlliance = prompter.get("alliance");
        isRed = (selectedAlliance == Alliance.RED);
        delay = prompter.get("delay");


        //telemetry.addData("Selected Alliance", team);
        telemetry.addData("Selected Delay", delay);
        telemetry.update();
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        launcher = new Launcher(hardwareMap);
        follower.setPose(start);
        follower.update();

        prompter = new Prompter(this);
        prompter.prompt("alliance", new OptionPrompt<>("Select Alliance", FlowerAuto.Alliance.RED, FlowerAuto.Alliance.BLUE))
                .prompt("delay", new ValuePrompt<>("Start Delay", Double.class, 0.0, 30.0, 0.0, 1.0))
                .showSummary()
                .onComplete(this::onPromptsComplete);

        while (!isStarted() && !isStopRequested()) {
            prompter.run();
            follower.update();
        }

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).heading(Interpolator.piecewise().until(0.0997, Interpolator.constant(path1Segment1Heading)).until(1, Interpolator.facingPoint(path1Segment2Target).reverse()));
    }

    public Path path2() {
        return Paths.curve(path1, point2Control1, point2Control2, point2Control3, point2Control4, point2Control5, point2Control6, point2Control7, point2Control8, point2).heading(Interpolator.piecewise().until(0.7647, Interpolator.tangent.reverse()).until(0.8607, Interpolator.linear(point2Segment2Start, point2Segment2End)).until(1, Interpolator.tangent));
    }

    public Path path3() {
        return Paths.curve(point2, point3Control1, point3).heading(Interpolator.piecewise().until(0.0609, Interpolator.constant(point3Segment1Heading)).until(0.255, Interpolator.linear(point3Segment2Start, point3Segment2End)).until(0.8576, Interpolator.tangent).until(0.9525, Interpolator.linear(point3Segment4Start, point3Segment4End)).until(1, Interpolator.facingPoint(point3Segment5Target).reverse()));
    }

    public Path path4() {
        return Paths.line(point3, point4).reverseTangent();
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
            long maxExposureMs = (long)(exposureControl.getMaxExposure(TimeUnit.MILLISECONDS)* ShooterConstants.exposureModifier);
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
}
