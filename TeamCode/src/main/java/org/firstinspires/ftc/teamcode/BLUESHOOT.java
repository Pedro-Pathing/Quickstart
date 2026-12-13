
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
import com.qualcomm.robotcore.util.ElapsedTime;

@Config
@Autonomous(name = "BlueShoot", group = "Autonomous")
public class BLUESHOOT extends LinearOpMode {

    // ---- Shooter ----
    public static double TARGET_RPM = 4500;
    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final PIDFCoefficients SHOOTER_PIDF =
            new PIDFCoefficients(12.5, 0.0, 1.0, 12.22);

    // ---- Intake and transfer ----
    static final double INTAKE_TICKS_PER_REV = 300;
    static final double INTAKE_RPM = 1100;
    static final double TRANSFER_POWER = 1.0;
    static final int FEED_DIRECTION = 1;
    static final int INTAKE_DIRECTION = -1;

    // ---- Shot timing ----
    static final double SPINUP_MS = 5000;
    static final double FEED_MS = 10000;
    static final double PUSH_MS = 500;
    static final double MIN_PAUSE_MS = 300;
    static final double MAX_PAUSE_MS = 1000;
    static final double SPEED_TOLERANCE_RPM = 150;

    private Follower follower;
    private DcMotorEx shooterMotor, intakeMotor;
    private DcMotor transferMotor;

    private boolean shooting = false;
    private boolean feathering = false;
    private boolean pushing = false;

    private final ElapsedTime pulseTimer = new ElapsedTime();

    private final PoseFactory poseFactory = PoseFactory.degrees();

    // ---- BLUE SIDE MIRRORED COORDINATES ----
    private final Pose start = poseFactory.of(83, 10, 270);
    private final Pose point1 = poseFactory.of(130, 95, 90);
    private final Pose point1Control1 = poseFactory.of(127, 25, 180);

    // Runs the intake and transfer together, or stops both
    private void runIntake(boolean on) {
        double intakeRpm = on ? INTAKE_DIRECTION * INTAKE_RPM : 0;

        intakeMotor.setVelocity(
                intakeRpm * INTAKE_TICKS_PER_REV / 60.0
        );

        transferMotor.setPower(
                on ? FEED_DIRECTION * TRANSFER_POWER : 0
        );
    }

    // Get up to speed, then pulse the feed for 10 seconds
    private Command shoot() {
        return sequential(
                instant(() -> shooting = true),
                waitMs(SPINUP_MS),

                instant(() -> {
                    feathering = true;
                    pushing = true;
                    runIntake(true);
                    pulseTimer.reset();
                }),

                waitMs(FEED_MS),

                instant(() -> {
                    shooting = false;
                    feathering = false;
                    pushing = false;
                    runIntake(false);
                })
        );
    }

    // Push for 0.5 seconds, then pause until the wheel recovers
    private void updateFeather(double measuredRpm) {
        if (!feathering) return;

        double ms = pulseTimer.milliseconds();

        boolean atSpeed =
                measuredRpm >= TARGET_RPM - SPEED_TOLERANCE_RPM;

        if (pushing && ms >= PUSH_MS) {
            pushing = false;
            runIntake(false);
            pulseTimer.reset();

        } else if (!pushing &&
                ms >= MIN_PAUSE_MS &&
                (atSpeed || ms >= MAX_PAUSE_MS)) {

            pushing = true;
            runIntake(true);
            pulseTimer.reset();
        }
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

        telemetry = new MultipleTelemetry(
                telemetry,
                FtcDashboard.getInstance().getTelemetry()
        );

        shooterMotor = hardwareMap.get(
                DcMotorEx.class, "shooterMotor"
        );

        intakeMotor = hardwareMap.get(
                DcMotorEx.class, "intakeMotor"
        );

        transferMotor = hardwareMap.get(
                DcMotor.class, "transferMotor"
        );

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor.setDirection(DcMotorSimple.Direction.FORWARD);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        shooterMotor.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                SHOOTER_PIDF
        );

        shooterMotor.setZeroPowerBehavior(
                DcMotor.ZeroPowerBehavior.FLOAT
        );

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

            shooterMotor.setVelocity(
                    targetRpm * SHOOTER_TICKS_PER_REV / 60.0
            );

            double measuredRpm =
                    shooterMotor.getVelocity() * 60.0
                    / SHOOTER_TICKS_PER_REV;

            updateFeather(measuredRpm);

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());

            telemetry.addData("Target RPM", targetRpm);
            telemetry.addData("Actual RPM", measuredRpm);

            if (follower.currentPath() != null) {
                telemetry.addData(
                        "Current path distance remaining",
                        follower.distanceToEndpoint()
                );

                telemetry.addData(
                        "Path number",
                        follower.pathIndex()
                );
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.curve(
                start,
                point1Control1,
                point1
        ).linear(start, point1);
    }
}
