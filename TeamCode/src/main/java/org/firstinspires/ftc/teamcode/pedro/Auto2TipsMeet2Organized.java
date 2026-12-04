package org.firstinspires.ftc.teamcode.pedro;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.groups.Groups.deadline;
import static com.pedropathing.ivy.groups.Groups.parallel;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import com.pedropathing.ivy.groups.Groups;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;

@Autonomous
public class Auto2TipsMeet2Organized extends LinearOpMode {

    private Follower follower;
    private LauncherPackage launcher;
    private Aim aim;
    private IntakePackage intake;
    private Constants.TeleopMode teleopMode = Constants.TeleopMode.NOT_SET;

    private final PoseFactory poseFactory = PoseFactory.degrees();


    //BestPath points
    private final Pose start = poseFactory.of(9.9262, 22.9026, 90);
    private final Pose flower1 = poseFactory.of(22.2208, 46.6802, 180);
    private final Pose flower1Control1 = poseFactory.of(27.4426, 36.983, 0);
    private final Pose flower2Start = poseFactory.of(22.2208, 46.6802, 180);
    private final Pose flower2 = poseFactory.of(57.2907, 120.6791, 90);
    private final Pose flower2Control1 = poseFactory.of(35.7664, 50.5537, 0);
    private final Pose flower2Control2 = poseFactory.of(10.9107, 118.0146, 0);
    private final Pose point3Start = poseFactory.of(57.2907, 120.6791, 90);
    private final Pose point3 = poseFactory.of(46.585, 123.0649, 90);
    private final Pose parkStart = poseFactory.of(46.585, 123.0649, 90);
    private final Pose park = poseFactory.of(9.5619, 124.6305, 0);
    private final Pose parkControl1 = poseFactory.of(27.402, 118.4699, 0);



    //Backup path; Starting from flower
    private final Pose backupShootBask1Start = poseFactory.of(10.92, 47.18, 180);
    private final Pose backupShootBask1 = poseFactory.of(54.2389, 16.7805, 90);
    private final Pose backupShootBask2Start = poseFactory.of(54.2389, 16.7805, 90);
    private final Pose backupShootBask2 = poseFactory.of(46.6105, 125.0257, 90);
    private final Pose backupShootBask2Control1 = poseFactory.of(71.0615, 41.6537, 0);
    private final Pose backupShootBask2Control2 = poseFactory.of(72.8451, 106.3178, 0);
    private final Pose backupParkStart = poseFactory.of(46.6105, 125.0257, 90);
    private final Pose backupPark = poseFactory.of(14.0898, 123.0851, 90);
    private final Pose backupParkControl1 = poseFactory.of(29.2911, 118.6198, 0);




    // Autonomous routine
    public Command autoRoutine() {
        return deadline(
                sequential(
                        launcher.autoTotalLaunch(),
                        intake.armDown(),
                        follow(follower, flower1()),
                        intake.runIntakeFor(2),
                        //intake.armUp(),
                        //check aprilTag
                        //(aim.hiveOriginalPose()) ? auto2Tips() : backUpauto1Tip()
                        //hiveOriginalPose() takes backUpauto1Tip all the time
                        backUpauto1Tip()
                ),
                Groups.loop(launcher.turretCorrecting(Position.x, Position.y, Position.rh))

        );
    }

    public Command auto2Tips() {
        return deadline(
                sequential(
                        follow(follower, shootingPose()),
                        launcher.autoTotalLaunch(),
                        intake.armDown(),
                        follow(follower, flower2()), //real path to flower
                        intake.runIntakeFor(2),
                        intake.armUp(),
                        follow(follower, park())//mainShootAndPark
                ),
                Groups.loop(launcher.turretCorrecting(Position.x, Position.y, Position.rh))

        );
    }

    public Command backUpauto1Tip() {
        return deadline(
                sequential(

                        follow(follower, backupShootBask1()),//backupShootAndScore(),
                        launcher.autoTotalLaunch(),
                        intake.armDown(),

                        follow(follower, backupShootBask2()),

                        intake.runIntakeFor(2),
                        parallel(
                                follow(follower, backupPark()),//backupShootAndScore(),
                                launcher.autoTotalLaunch()
                        ),
                        intake.armUp()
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
        intake = new IntakePackage(hardwareMap, gamepad1, telemetry);
        launcher = new LauncherPackage(hardwareMap, gamepad1, telemetry, aim, teleopMode);
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            aim.update();
            launcher.update(Position.x, Position.y, Position.rh);
            Scheduler.execute();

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
            Position.rh = follower.pose().heading(); //0 is right, pi / 2 is up
        }
    }


    //auto2Tips
    public Path flower1() {
        return Paths.curve(start, flower1Control1, flower1).linear(start, flower1);
    }

    public Path shootingPose() {
        return Paths.curve(flower2Start, flower2Control1, flower2Control2, flower2).linear(flower2Start, flower2);
    }

    public Path flower2() {
        return Paths.line(point3Start, point3).linear(point3Start, point3);
    }

    public Path park() {
        return Paths.curve(parkStart, parkControl1, park).linear(parkStart, park);
    }




    //backUp1TIp
    public Path backupShootBask1() {
        return Paths.line(backupShootBask1Start, backupShootBask1).linear(start, backupShootBask1);
    }

    public Path backupShootBask2() {
        return Paths.curve(backupShootBask2Start, backupShootBask2Control1, backupShootBask2Control2, backupShootBask2).linear(backupShootBask2Start, backupShootBask2);
    }

    public Path backupPark() {
        return Paths.curve(backupParkStart, backupParkControl1, backupPark).linear(backupParkStart, backupPark);
    }


    }
