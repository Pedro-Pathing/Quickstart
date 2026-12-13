package org.firstinspires.ftc.teamcode;

import org.firstinspires.ftc.teamcode.pedro.Constants;

import static com.pedropathing.api.Paths.*;
import com.pedropathing.api.Paths;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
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
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Config
@Autonomous(name = "AutoPath3", group = "Autonomous")
public class REDSHOOT extends LinearOpMode {

    // ---- Shooter ----
    public static double TARGET_RPM = 6000;
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final PIDFCoefficients SHOOTER_PIDF = new PIDFCoefficients(12.5, 0.0, 1.0, 12.22);

    // ---- Intake and transfer (same directions as Teleeop) ----
    static final double INTAKE_TICKS_PER_REV = 300;
    static final double INTAKE_RPM = 1100;
    static final double TRANSFER_POWER = 1.0;
    static final int FEED_DIRECTION = 1;    // transfer while shooting (right trigger + B)
    static final int INTAKE_DIRECTION = -1; // intake pulling in (left bumper)

    // ---- Shot timing ----
    static final double SPINUP_MS = 5000; // shooter runs alone first
    static final double FEED_MS = 4000;   // then transfer + shooter together (4 balls)

    private Follower follower;
    private DcMotorEx shooterMotor, intakeMotor;
    private DcMotor transferMotor;
    private boolean shooting = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(59, 10, 270);
    private final Pose point1 = poseFactory.of(12, 95, 90);
    private final Pose point1Control1 = poseFactory.of(15, 25, 0);

    // Runs the intake and transfer together, or stops both
    private void runIntake(boolean on) {
        double intakeRpm = on ? INTAKE_DIRECTION * INTAKE_RPM : 0;
        intakeMotor.setVelocity(intakeRpm * INTAKE_TICKS_PER_REV / 60.0);
        transferMotor.setPower(on ? FEED_DIRECTION * TRANSFER_POWER : 0);
    }

    // Spin up 2 s, then feed for 4 s with the shooter still running
    private Command shoot() {
        return sequential(
                instant(() -> shooting = true),
                waitMs(SPINUP_MS),
                instant(() -> runIntake(true)),
                waitMs(FEED_MS),
                instant(() -> {
                    shooting = false;
                    runIntake(false);
                })
        );
    }

    // Autonomous routine: shoot, then drive the path
    public Command autoRoutine() {
        return sequential(
                shoot(),
                follow(follower, path1())
        );
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");
        transferMotor = hardwareMap.get(DcMotor.class, "transferMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooterMotor.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER, SHOOTER_PIDF);
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            double targetRpm = 0;
            if (shooting) {
                targetRpm = TARGET_RPM;
            }
            shooterMotor.setVelocity(targetRpm * SHOOTER_TICKS_PER_REV / 60.0);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Actual RPM", shooterMotor.getVelocity() * 60.0 / SHOOTER_TICKS_PER_REV);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(start, point1Control1, point1).linear(start, point1);
    }
}