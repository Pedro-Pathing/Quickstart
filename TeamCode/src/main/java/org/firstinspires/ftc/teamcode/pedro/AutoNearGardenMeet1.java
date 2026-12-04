package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous
public class AutoNearGardenMeet1 extends LinearOpMode {

    private Follower follower;
    private LauncherPackage launcher;
    private Aim aim;
    private Constants.TeleopMode teleopMode = Constants.TeleopMode.NOT_SET;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    private final Pose start = poseFactory.of(115.533, 132.049, 270);
    private final Pose point1 = poseFactory.of(115.5639, 122.8042, 270);
    private final Pose bLuepathStart = poseFactory.of(115.5639, 122.8042, 270);
    private final Pose bLuepath = poseFactory.of(130, 47.7049, 270); //add 8 to x to ensure parking?
    private final Pose bLuepathControl1 = poseFactory.of(127.6029, 94.8648, 0);


    // Autonomous routine
    public Command autoRoutine() {
        return deadline(
                sequential(
                        follow(follower, path1()),
                        launcher.autoTotalLaunch(),
                        follow(follower, bLuepath())
                ),
                Groups.loop(launcher.turretCorrecting(Position.x, Position.y, Position.rh))

        );
    }

    @Override
    public void runOpMode() {
        while(teleopMode == Constants.TeleopMode.NOT_SET) {
            if (gamepad1.yWasPressed()) {
                teleopMode = Constants.TeleopMode.RED;
            }
            if (gamepad1.xWasPressed()) {
                teleopMode = Constants.TeleopMode.BLUE;
            }
            telemetry.addLine("Press x for blue, and y for red");
            telemetry.update();
        }
        aim = new Aim(hardwareMap, telemetry, teleopMode);
        launcher = new LauncherPackage(hardwareMap, gamepad1, telemetry, aim, teleopMode);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            aim.update();
            launcher.update(Position.x, Position.y, Position.rh);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
            Position.x = follower.pose().x();
            Position.y = follower.pose().y();
            Position.rh = follower.pose().heading();
        }
    }

    public Path path1() {
        return Paths.line(start, point1).linear(start, point1);
    }

    public Path bLuepath() {
        return Paths.curve(bLuepathStart, bLuepathControl1, bLuepath).linear(bLuepathStart, bLuepath);
    }


}
