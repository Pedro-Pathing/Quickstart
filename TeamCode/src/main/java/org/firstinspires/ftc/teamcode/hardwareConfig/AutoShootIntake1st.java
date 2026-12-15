package org.firstinspires.ftc.teamcode.hardwareConfig;

import static com.pedropathing.ivy.Scheduler.schedule;
import static com.pedropathing.ivy.pedro.PedroCommands.hold;

import com.pedropathing.api.Paths;
import com.pedropathing.api.PoseFactory;
import com.pedropathing.follower.Follower;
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
    private static final long SPIN_UP_MS = 4500 ;
    private static final long FEED_MS = 3000;

    // Back up this far (inches), then go forward the same distance after turning
    private static final double MOVE_DISTANCE = 12;
    // Time given for the 90-degree turn (milliseconds)
    private static final long TURN_MS = 1500;

    private Follower follower;
    private DcMotorEx launcher;
    private CRServo windmillServo;
    private DcMotor intake;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // Start: facing the wall (270 degrees)
    private final Pose start = poseFactory.of(56.636, 8.636, 270);
    // Back up straight (still facing 270)
    private final Pose backedUp = poseFactory.of(56.636, 8.636 + MOVE_DISTANCE, 270);
    // Turn right in place (270 to 180)
    private final Pose turned = poseFactory.of(56.636, 8.636 + MOVE_DISTANCE, 180);
    // Go forward the same distance (facing 180)
    private final Pose forwarded = poseFactory.of(56.636 - MOVE_DISTANCE, 8.636 + MOVE_DISTANCE, 180);
    // Final path end, from your AutoPath code (-180 is the same as 180)
    private final Pose pathEnd = poseFactory.of(0, 8.23, 180);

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

        // 1. Shoot
        shoot();

        // 2. Back up
        drivePath(Paths.line(start, backedUp).linear(start, backedUp));

        // 3. Turn 90 degrees right
        turnTo(turned);

        // 4. Go forward the same distance
        drivePath(Paths.line(turned, forwarded).linear(turned, forwarded));

        // 5. Run the path with the intake on
        intake.setPower(1.0);
        drivePath(Paths.line(forwarded, pathEnd).linear(forwarded, pathEnd));
        intake.setPower(0);

        while (opModeIsActive()) {
            follower.update();
            showTelemetry();
        }
    }

    // Shooting function from your AutoShoot code
    private void shoot() {
        launcher.setVelocity(LAUNCHER_VELOCITY);
        waitMs(SPIN_UP_MS);

        windmillServo.setPower(1);
        waitMs(FEED_MS);

        launcher.setVelocity(0);
        windmillServo.setPower(0);
    }

    // Follows a path and waits until it finishes
    private void drivePath(Path path) {
        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
            showTelemetry();
        }
    }

    // Turns in place by holding a pose with the same x,y and a new heading
    private void turnTo(Pose pose) {
        Scheduler.reset();
        schedule(hold(follower, pose));
        long end = System.currentTimeMillis() + TURN_MS;
        while (opModeIsActive() && System.currentTimeMillis() < end) {
            follower.update();
            Scheduler.execute();
            showTelemetry();
        }
        Scheduler.reset();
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
        telemetry.update();
    }
}