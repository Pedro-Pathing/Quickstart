package org.firstinspires.ftc.teamcode;
import org.firstinspires.ftc.teamcode.pedro.Constants;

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
import static com.pedropathing.ivy.groups.Groups.sequential;
import static com.pedropathing.ivy.pedro.PedroCommands.follow;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;

@Autonomous(name = "AutoPath", group = "Autonomous")
public class AutoPath extends LinearOpMode {

    // ---- Change these ----
    static final double TARGET_RPM = 500;
    static final double SPINUP_MS = 2000; // shooter runs alone first
    static final double FEED_MS = 4000;   // then transfer + shooter together (4 balls)
    static final double INTAKE_POWER = 1.0;
    static final double TRANSFER_POWER = 1.0;
    static final double TICKS_PER_REV = 28.0;

    private Follower follower;
    private DcMotorEx shooter;
    private DcMotor intake, transfer;
    private boolean shooterOn = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(56, 8, 90);
    private final Pose path1 = poseFactory.of(55.9983, 8.0423, 180);
    private final Pose point2 = poseFactory.of(19.1403, 94.0213, -97.9585);
    private final Pose point2Control1 = poseFactory.of(11.5828, 39.9631, 0);

    private double shooterRpm() {
        return Math.abs(shooter.getVelocity()) * 60.0 / TICKS_PER_REV;
    }

    // Spin up 2 s, then feed for 4 s with the shooter still running
    private Command shoot() {
        return sequential(
                instant(() -> shooterOn = true),
                waitMs(SPINUP_MS),
                instant(() -> {
                    transfer.setPower(TRANSFER_POWER);
                    intake.setPower(INTAKE_POWER);
                }),
                waitMs(FEED_MS),
                instant(() -> {
                    shooterOn = false;
                    transfer.setPower(0);
                    intake.setPower(0);
                })
        );
    }

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                shoot(),                                        // preload
                instant(() -> intake.setPower(INTAKE_POWER)),
                follow(follower, path2()),
                instant(() -> intake.setPower(0)),
                shoot()
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();

        // Match these names and directions to TellyOp
        shooter = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        transfer = hardwareMap.dcMotor.get("transferMotor");
        intake = hardwareMap.dcMotor.get("intakeMotor");
        shooter.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER); // no PID needed
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            // Full power below target, off above it
            shooter.setPower(shooterOn && shooterRpm() < TARGET_RPM ? 1.0 : 0.0);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Shooter RPM", shooterRpm());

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
        return Paths.curve(path1, point2Control1, point2).reverseTangent();
    }
}