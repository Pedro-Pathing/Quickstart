package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@Autonomous(name = "Auto_BioBuzz_Minor_Shoot_v3", group = "Autonomous")
public class Auto_BioBuzz_Minor_Shoot_v3 extends LinearOpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;

    // Poses
    private final Pose START_POSE = new Pose(90.84, 89.75, Math.toRadians(89.8));
    private final Pose SHOOT_POSE = new Pose(73.15, 53.59, Math.toRadians(36.64));
    private final Pose PARK_POSE  = new Pose(26.37, 84.35, Math.toRadians(90.0));


    // Shooter settings
    public final double SHOOT_RPM = 2440;
    public final double HOLD_REVERSE_RPM = -400;
    public final double TICKS_PER_REV = 28;
    public final double LAUNCHER_P = 26.0;
    public final double LAUNCHER_I = 0.0;
    public final double LAUNCHER_D = 0.0;
    public final double LAUNCHER_F = 13.0;

    public final long SHOOT_DURATION_MS = 3000;
    public final long WINDMILL_DELAY_MS = 1000;

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake");

        // Hardware
        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_P, LAUNCHER_I, LAUNCHER_D, LAUNCHER_F));
        launcher.setVelocity(0);

        try {
            windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        } catch (Exception e) {
            windmillCR = null;
        }

        // Follower
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        telemetry.addData("Status", "Ready");
        telemetry.addData("Start", "X=%.2f Y=%.2f H=%.1f", START_POSE.x(), START_POSE.y(), Math.toDegrees(START_POSE.heading()));
        telemetry.update();

        waitForStart();

        // 1. Drive to shoot position (with reverse hold)
        telemetry.addLine("Driving to shoot position...");
        telemetry.update();
        sleep(10000);
        goToPoseWithHold(SHOOT_POSE);

        // 2. Shoot
        telemetry.addLine("Shooting...");
        telemetry.update();
        shoot(SHOOT_DURATION_MS, SHOOT_RPM);

        // 3. Drive to park
        telemetry.addLine("Driving to park...");
        telemetry.update();
        goToPose(PARK_POSE);

        // Stop everything
        follower.stop();
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);

        // Save final pose for teleop
        PoseStorage.currentPose = follower.pose();

        telemetry.addLine("Done");
        telemetry.addData("Saved pose", "X=%.2f Y=%.2f H=%.1f",
                follower.pose().x(), follower.pose().y(), Math.toDegrees(follower.pose().heading()));
        telemetry.update();
    }

    private void goToPoseWithHold(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);

        double holdTps = HOLD_REVERSE_RPM * TICKS_PER_REV / 60.0;

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            launcher.setVelocity(holdTps);
            if (windmillCR != null) windmillCR.setPower(0.15);
            intake.setPower(0);
            follower.update();
        }
        follower.stop();
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
    }

    private void goToPose(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();
    }

    private void shoot(long durationMs, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - startMs < durationMs) {
            long elapsed = System.currentTimeMillis() - startMs;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }
            intake.setPower(0.25);
            follower.update();
        }
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
    }
}
