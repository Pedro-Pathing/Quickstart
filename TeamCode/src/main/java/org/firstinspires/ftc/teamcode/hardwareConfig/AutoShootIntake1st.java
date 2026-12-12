package org.firstinspires.ftc.teamcode.hardwareConfig;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.commands.Commands.instant;
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;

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

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous
public class AutoShootIntake1st extends LinearOpMode {

    // Shooter settings (from your AutoShoot code)
    private static final double LAUNCHER_VELOCITY = 1120;
    private static final long SPIN_UP_MS = 4000;
    private static final long FEED_MS = 3000;

    // How far to back up (inches). Must leave enough room to turn 90 degrees.
    private static final double BACK_DISTANCE = 12;
    // How far to drive forward after turning (inches). Same distance as backing up.
    private static final double FORWARD_DISTANCE = BACK_DISTANCE;

    private Follower follower;
    private DcMotorEx launcher;
    private CRServo windmillServo;
    private DcMotor intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start: robot faces the wall (270 degrees)
    private final Pose start = poseFactory.of(56.636, 8.636, 270);
    // Back up away from the wall, turning 90 degrees right (270 -> 180)
    private final Pose backAndTurn = poseFactory.of(56.636, 8.636 + BACK_DISTANCE, 180);
    // Drive forward the same distance, staying at 180 degrees
    private final Pose forwardToWall = poseFactory.of(56.636 - FORWARD_DISTANCE, 8.636 + BACK_DISTANCE, 180);
    // Final path target, from your AutoPath code (heading -180 is the same as 180)
    private final Pose path1End = poseFactory.of(0, 8.23, 180);

    // Routine: back up + turn, then forward and the final path, with the intake running
    public Command autoRoutine() {
        return sequential(
                follow(follower, backUpAndTurn()),
                instant(() -> intake.setPower(1.0)),
                follow(follower, forwardWithIntake()),
                follow(follower, finalPath()),
                instant(() -> intake.setPower(0))
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        windmillServo = hardwareMap.get(CRServo.class, "windmillServo");
        intake = hardwareMap.get(DcMotor.class, "intake");

        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setVelocityPIDFCoefficients(40, 0, 0, 12.5);
        launcher.setVelocity(0);
        windmillServo.setPower(0);
        intake.setPower(0);

        waitForStart();

        shoot();                   // shoot first, standing at the start pose
        schedule(autoRoutine());   // then move and intake

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();
            showTelemetry();
        }

        intake.setPower(0);
    }

    // Shooting function from your AutoShoot code
    private void shoot() {
        // 1. Spin up the launcher
        launcher.setVelocity(LAUNCHER_VELOCITY);
        waitMs(SPIN_UP_MS);

        // 2. Feed the balls
        windmillServo.setPower(1);
        waitMs(FEED_MS);

        // 3. Stop the shooter
        launcher.setVelocity(0);
        windmillServo.setPower(0);
    }

    // Waits while still updating the follower so the robot holds its position
    private void waitMs(long ms) {
        long end = System.currentTimeMillis() + ms;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            follower.update();
            showTelemetry();
        }
    }

    private void showTelemetry() {
        telemetry.addData("x", follower.pose().x());
        telemetry.addData("y", follower.pose().y());
        telemetry.addData("heading", follower.pose().heading());
        if (follower.currentPath() != null) {
            telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
            telemetry.addData("Path number", follower.pathIndex());
        }
        telemetry.update();
    }

    public Path backUpAndTurn() {
        return Paths.line(start, backAndTurn).linear(start, backAndTurn);
    }

    public Path forwardWithIntake() {
        return Paths.line(backAndTurn, forwardToWall).linear(backAndTurn, forwardToWall);
    }

    // Your path to x = 0, starting from where the robot actually is after the forward leg
    public Path finalPath() {
        return Paths.line(forwardToWall, path1End).linear(forwardToWall, path1End);
    }
}