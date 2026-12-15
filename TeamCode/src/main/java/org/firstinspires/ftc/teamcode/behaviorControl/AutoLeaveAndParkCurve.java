package org.firstinspires.ftc.teamcode.behaviorControl;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import com.pedropathing.ivy.Command;
import com.pedropathing.ivy.Scheduler;
import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.*;
import static com.pedropathing.ivy.groups.Groups.race;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class AutoLeaveAndParkCurve extends LinearOpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private CRServo windmillServo;

    // Shooting settings (same speed as TeleOp).
    private static final int LAUNCHER_TARGET_VELOCITY = 1120;
    private static final int LAUNCHER_READY_VELOCITY = 1060; // close enough to start feeding
    private static final int SPIN_UP_TIMEOUT_MS = 3000;      // never wait longer than this
    private static final int SHOOT_TIME_MS = 3000;           // how long the windmill feeds

    // Windmill speed: 1.0 is full power, lower is slower.
    private static final double WINDMILL_POWER = 0.8;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59.6038, 10.5438, 270);
    private final Pose path1 = poseFactory.of(12.7095, 97.2627, 270);
    private final Pose path1Control1 = poseFactory.of(4.0877, 60.4366, 0);

    // Spin up, feed, then turn everything off.
    public Command shoot() {
        return sequential(
                instant(() -> launcher.setVelocity(LAUNCHER_TARGET_VELOCITY)),
                race(
                        waitUntil(() -> launcher.getVelocity() >= LAUNCHER_READY_VELOCITY),
                        waitMs(SPIN_UP_TIMEOUT_MS)
                ),
                instant(() -> windmillServo.setPower(WINDMILL_POWER)),
                waitMs(SHOOT_TIME_MS),
                instant(() -> {
                    windmillServo.setPower(0);
                    launcher.setVelocity(0);
                })
        );
    }

    // Autonomous routine: shoot first, then drive the curve.
    public Command autoRoutine() {
        return sequential(
                shoot(),
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(40, 0, 0, 12.5));

        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        windmillServo.setDirection(DcMotorSimple.Direction.FORWARD);
        windmillServo.setPower(0);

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
            telemetry.addData("Launcher velocity", launcher.getVelocity());

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, path1Control1, path1).constant(path1);
    }
}