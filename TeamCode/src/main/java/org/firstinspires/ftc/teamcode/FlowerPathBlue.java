package org.firstinspires.ftc.teamcode;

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
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;

import org.firstinspires.ftc.teamcode.pedro.Constants;

@Autonomous(name = "FlowerPathBlue", group = "Autonomous")
public class FlowerPathBlue extends LinearOpMode {

    private Follower follower;
    private DcMotorEx shooterMotor;
    private DcMotorEx transferMotor;
    private DcMotorEx intakeMotor;

    private boolean readyToShoot = false;

    private final PoseFactory poseFactory = PoseFactory.degrees();

    private final Pose start = poseFactory.of(82.5, 131.5, 270);
    private final Pose path1 = poseFactory.of(82.5, 131.5, 90);
    private final Pose point2Start = poseFactory.of(82.5, 131.5, 90);
    private final Pose point2 = poseFactory.of(119.9844, 94.5878, 0);
    private final Pose point2Control1 = poseFactory.of(110.4428, 119.7781, 180);
    private final Pose point3 = poseFactory.of(132.4871, 94.3775, 359.0363);
    private final Pose point4Start = poseFactory.of(132.4871, 94.3775, 0);
    private final Pose point4 = poseFactory.of(116.4549, 94.7483, 0);
    private final Pose point5 = poseFactory.of(132.9179, 94.6178, 359.5458);
    private final Pose point6Start = poseFactory.of(132.9179, 94.6178, 0);
    private final Pose point6 = poseFactory.of(114.6283, 94.217, 0);
    private final Pose point7Start = poseFactory.of(114.6283, 94.217, 0);
    private final Pose point7 = poseFactory.of(81.0592, 8.3184, 270);
    private final Pose point7Control1 = poseFactory.of(133.7371, 34.7924, 180);
    private final Pose point7Control2 = poseFactory.of(84.9443, 35.8229, 180);
    private final Pose point8Start = poseFactory.of(81.0592, 8.3184, 270);
    private final Pose point8 = poseFactory.of(127.4997, 22.9577, 180);
    private final Pose point8Control1 = poseFactory.of(55.7221, 29.3919, 180);

    // Autonomous routine
    public Command autoRoutine() {
        return sequential(
                follow(follower, path1()),
                shootFor(3000),
                follow(follower, path2()),
                intakeDuring(sequential(
                        follow(follower, path3()),
                        waitMs(2000)
                )),
                follow(follower, path4()),
                intakeDuring(sequential(
                        follow(follower, path5()),
                        waitMs(2000)
                )),
                follow(follower, path6()),
                follow(follower, path7()),
                shootFor(5000),
                follow(follower, path8())
        );
    }

    // Runs the shooter for the given time, then stops it
    private Command shootFor(int ms) {
        return sequential(
                instant(() -> {
                    readyToShoot = false;
                }),
                race(
                        waitMs(ms),
                        infinite(() -> runShooter())
                ),
                instant(() -> stopMechanisms())
        );
    }

    // Runs the intake while the given command runs, then stops it
    private Command intakeDuring(Command command) {
        return sequential(
                race(
                        command,
                        infinite(() -> runIntake())
                ),
                instant(() -> stopMechanisms())
        );
    }

    // Spin to Teleeop.SHOOTER_RPM; once within tolerance, run transfer and intake
    private void runShooter() {
        double measuredRpm = shooterMotor.getVelocity() * 60.0 / Teleeop.SHOOTER_TICKS_PER_REV;

        if (measuredRpm >= Teleeop.SHOOTER_RPM - Teleeop.SHOOTER_RPM_TOLERANCE) {
            readyToShoot = true;
        }

        shooterMotor.setVelocity(
                Teleeop.rpmToTicksPerSec(Teleeop.SHOOTER_RPM, Teleeop.SHOOTER_TICKS_PER_REV));
        // Transfer and intake stay off until the shooter is ready
        transferMotor.setPower(readyToShoot ? Teleeop.TRANSFER_POWER : 0);
        double intakeRpm = readyToShoot ? Teleeop.INTAKE_RPM : 0;
        intakeMotor.setVelocity(
                Teleeop.rpmToTicksPerSec(intakeRpm, Teleeop.INTAKE_TICKS_PER_REV));
    }

    // Same as teleeop left bumper: intake and transfer in, shooter slowly backwards
    // so balls don't leave through the shooter early
    private void runIntake() {
        intakeMotor.setVelocity(
                Teleeop.rpmToTicksPerSec(Teleeop.INTAKE_RPM, Teleeop.INTAKE_TICKS_PER_REV));
        transferMotor.setPower(Teleeop.TRANSFER_POWER);
        shooterMotor.setVelocity(
                Teleeop.rpmToTicksPerSec(-Teleeop.SHOOTER_REVERSE_RPM, Teleeop.SHOOTER_TICKS_PER_REV));
    }

    private void stopMechanisms() {
        shooterMotor.setVelocity(0);
        transferMotor.setPower(0);
        intakeMotor.setVelocity(0);
    }

    private void initShooter() {
        shooterMotor = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        transferMotor = hardwareMap.get(DcMotorEx.class, "transferMotor");
        intakeMotor = hardwareMap.get(DcMotorEx.class, "intakeMotor");

        intakeMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        intakeMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        transferMotor.setMode(DcMotor.RunMode.RUN_WITHOUT_ENCODER);

        shooterMotor.setDirection(DcMotorSimple.Direction.REVERSE);
        shooterMotor.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        boolean pidfTuned = Teleeop.SHOOTER_PIDF.p != 0 || Teleeop.SHOOTER_PIDF.i != 0
                || Teleeop.SHOOTER_PIDF.d != 0 || Teleeop.SHOOTER_PIDF.f != 0;
        if (pidfTuned) {
            shooterMotor.setPIDFCoefficients(
                    DcMotor.RunMode.RUN_USING_ENCODER, Teleeop.SHOOTER_PIDF);
        }
        shooterMotor.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);
    }

    @Override
    public void runOpMode() {
        Scheduler.reset();
        follower = Constants.create(hardwareMap);
        follower.setPose(start);
        follower.update();
        initShooter();

        waitForStart();
        schedule(autoRoutine());

        while (opModeIsActive()) {
            follower.update();
            Scheduler.execute();

            telemetry.addData("x", follower.pose().x());
            telemetry.addData("y", follower.pose().y());
            telemetry.addData("heading", follower.pose().heading());
            telemetry.addData("Shooter RPM",
                    shooterMotor.getVelocity() * 60.0 / Teleeop.SHOOTER_TICKS_PER_REV);
            telemetry.addData("Ready to shoot", readyToShoot);

            if (follower.currentPath() != null) {
                telemetry.addData("Current path distance remaining", follower.distanceToEndpoint());
                telemetry.addData("Path number", follower.pathIndex());
            }

            telemetry.update();
        }
    }

    public Path path1() {
        return Paths.line(start, path1).constant(path1);
    }

    public Path path2() {
        return Paths.curve(point2Start, point2Control1, point2).linear(point2Start, point2);
    }

    public Path path3() {
        return Paths.line(point2, point3).tangent();
    }

    public Path path4() {
        return Paths.line(point4Start, point4).linear(point4Start, point4);
    }

    public Path path5() {
        return Paths.line(point4, point5).tangent();
    }

    public Path path6() {
        return Paths.line(point6Start, point6).linear(point6Start, point6);
    }

    public Path path7() {
        return Paths.curve(point7Start, point7Control1, point7Control2, point7).linear(point7Start, point7);
    }

    public Path path8() {
        return Paths.curve(point8Start, point8Control1, point8).linear(point8Start, point8);
    }
}