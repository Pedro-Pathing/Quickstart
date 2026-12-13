package org.firstinspires.ftc.teamcode;

import com.pedropathing.api.Paths;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous(name = "Autoflower", group = "Autonomous")
public class flowerauto extends LinearOpMode {

    private Follower follower;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 270);
    private final Pose path1 = poseFactory.of(55.993, 8.429, 270);
    private final Pose point2Start = poseFactory.of(55.993, 8.429, 180);
    private final Pose point2 = poseFactory.of(9.3395, 46.7015, 180);
    private final Pose point2Control1 = poseFactory.of(50.3218, 45.6973, 0);
    private final Pose point3 = poseFactory.of(10.8504, 46.7059, -179.8356);
    private final Pose point4Start = poseFactory.of(10.8504, 46.7059, 180);
    private final Pose point4 = poseFactory.of(8.5663, 46.8232, 180);
    private final Pose point5Start = poseFactory.of(8.5663, 46.8232, 180);
    private final Pose point5 = poseFactory.of(63.213, 128.3692, 90);
    private final Pose point5Control1 = poseFactory.of(41.7551, 57.3677, 0);
    private final Pose point5Control2 = poseFactory.of(29.4002, 119.7985, 0);
    private final Pose point6Start = poseFactory.of(63.213, 128.3692, 90);
    private final Pose point6 = poseFactory.of(46.894, 132.744, 90);
    private final Pose point6Control1 = poseFactory.of(47.8947, 114.4116, 0);
    private final Pose point7 = poseFactory.of(47.0419, 128.5863, 92.0374);
    private final Pose point8 = poseFactory.of(46.9233, 132.7167, 91.6441);
    private final Pose point9Start = poseFactory.of(46.9233, 132.7167, 180);
    private final Pose point9 = poseFactory.of(62.5558, 127.2296, 90);
    private final Pose point10 = poseFactory.of(13.2514, 122.605, 5.3584);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                follow(follower, path2()),
                follow(follower, path3()),
                follow(follower, path4()),
                follow(follower, path5()),
                follow(follower, path6()),
                follow(follower, path7()),
                follow(follower, path8()),
                follow(follower, path9()),
                follow(follower, path10())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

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
        return Paths.line(start, path1).linear(start, path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).reverseTangent();
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.curve(point5Start, point5Control1, point5Control2, point5).linear(point5Start, point5);
    }

    public Path path6() {
        return Paths.curve(point6Start, point6Control1, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.line(point6, point7).reverseTangent();
    }

    public Path path8() {
        return Paths.line(point7, point8).tangent();
    }

    public Path path9() {
        return Paths.line(point9Start, point9).linear(point9Start, point9);
    }

    public Path path10() {
        return Paths.line(point9, point10).reverseTangent();
    }
}
