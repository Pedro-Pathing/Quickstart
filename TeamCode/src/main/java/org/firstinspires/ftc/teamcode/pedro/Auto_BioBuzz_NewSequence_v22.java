package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;

import com.qualcomm.hardware.limelightvision.LLResult;
import com.qualcomm.hardware.limelightvision.LLResultTypes.FiducialResult;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.eventloop.opmode.Autonomous;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

import java.util.List;

@Autonomous(name = "Auto_BioBuzz_NewSequence_v22", group = "Autonomous")
public class Auto_BioBuzz_NewSequence_v22 extends LinearOpMode {

    private Follower follower;

    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo windmillCR;
    private Servo leftIntake;
    private Limelight3A limelight;

    // SHOOTER SETTINGS
    private final double TICKS_PER_REV = 28;
    private final double LAUNCHER_KP = 23.0;
    private final double LAUNCHER_KI = 0.0;
    private final double LAUNCHER_KD = 0.0;
    private final double LAUNCHER_KF = 10.0;
    private final long WINDMILL_DELAY_MS = 1000;
    private final long SHOOT_DURATION_MS = 3000;
    private final double SHOOT_RPM = 2700;

    // ARM SETTINGS
    private final double SERVO_POS_0 = 0.02;
    private final double SERVO_POS_90 = 0.56;

    // MOVEMENT SETTINGS
    private final double ARRIVE_DISTANCE = 0.6;
    private final double HEADING_TOLERANCE = 1.0;
    private final double FINAL_DRIVE_POWER = 0.12;
    private final double SLOW_DRIVE_POWER = 0.05;
    private final double TURN_POWER = 0.10;

    // ==================== ROUTE POSES ====================

    private final Pose startPose =
            new Pose(-92.73, 13.05, Math.toRadians(181.41));

    private final Pose gardenPose1 =
            new Pose(-74.31, 89.52, Math.toRadians(180.99));

    private final Pose gardenPose2 =
            new Pose(-93.15, 89.55, Math.toRadians(180.92));

    private final Pose checkPose =
            new Pose(-83.10, 84.05, Math.toRadians(134.70));

    private final Pose notVisiblePose =
            new Pose(-75.55, 49.61, Math.toRadians(146.68));

    private final Pose longStraightTurn =
            new Pose(-51.79, 15.26, Math.toRadians(89.05));

    private final Pose intermediatePose =
            new Pose(-51.79, 55.89, Math.toRadians(92));

    private final Pose longStraightPose =
            new Pose(-51.79, 15.26, Math.toRadians(0.12));

    private final Pose returnToStartArea =
            new Pose(52.54, 15.21, Math.toRadians(358.91));

    private final Pose shootPose =
            new Pose(90, 19, Math.toRadians(360));

    private final Pose firstFlowerStartPose =
            new Pose(55.78, 33.23, Math.toRadians(360));

    private final Pose firstFlowerCollection1 =
            new Pose(82.72, 33.58, Math.toRadians(358.36));

    private final Pose firstFlowerCollection2 =
            new Pose(82.72, 38.01, Math.toRadians(358.36));

    private final Pose afterFirstFlowerTurn =
            new Pose(82.72, 38.01, Math.toRadians(10));

    private final Pose secondFlowerStartPose2 =
            new Pose(-34.41, 77.39, Math.toRadians(90));

    private final Pose secondFlowerCollection1 =
            new Pose(-34.25, 83.21, Math.toRadians(90.11));

    private final Pose secondFlowerCollection2 =
            new Pose(-38.61, 83.21, Math.toRadians(90.11));

    private final Pose secondFlowerStartPose2Part2 =
            new Pose(-38.56, 54.46, Math.toRadians(88.97));

    private final Pose parkPose =
            new Pose(81.53, 54.06, Math.toRadians(90));

    private final Pose parkPose2 =
            new Pose(81.16, 83.75, Math.toRadians(89.70));

    @Override
    public void runOpMode() {

        // ==================== HARDWARE ====================

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftIntake = hardwareMap.get(Servo.class, "leftintake");
        leftIntake.setPosition(SERVO_POS_0);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);

        launcher.setPIDFCoefficients(
                DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF)
        );

        launcher.setVelocity(0);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        telemetry.addLine("Auto_BioBuzz_NewSequence_v22 Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==================== START SEQUENCE ====================

        shoot(SHOOT_RPM);

        goToPose(gardenPose1, false);

        intakeOnAndSlowMove(gardenPose2, 2500);

        goToPose(checkPose, false);

        boolean tags3839Visible = isTagVisible(38) || isTagVisible(39);

        if (!tags3839Visible) {
            // ==================== TAGS 38/39 NOT VISIBLE ====================
            telemetry.addLine("Tags 38/39 not visible");
            telemetry.update();

            // Modified path: notVisiblePose → intermediatePose → longStraightTurn → longStraightPose
            goToPose(notVisiblePose, false);
            goToPose(intermediatePose, false);
            goToPose(longStraightTurn, false);
            goToPose(longStraightPose, false);

            // Rest remains the same
            slowGoToPose(returnToStartArea);

            goToPose(shootPose, false);
            shoot(SHOOT_RPM);

            doFirstFlowerAndHiveCheck();

        } else {
            // ==================== TAGS 38/39 ARE VISIBLE ====================
            telemetry.addLine("Tags 38/39 visible");
            telemetry.update();

            goToPose(notVisiblePose, false);
            shoot(SHOOT_RPM);

            goToPose(secondFlowerStartPose2, false);
            setAxon(SERVO_POS_90, 400);

            goToPose(secondFlowerCollection1, false);
            intakeOnAndSlowMove(secondFlowerCollection2, 2000);

            goToPose(secondFlowerStartPose2Part2, false);
            setAxon(SERVO_POS_0, 400);

            goToPose(intermediatePose, false);
            goToPose(longStraightTurn, false);
            goToPose(longStraightPose, false);
            slowGoToPose(returnToStartArea);

            goToPose(shootPose, false);
            shoot(SHOOT_RPM);

            doFirstFlowerAndHiveCheck();
        }

        stopAll();
        limelight.stop();

        PoseStorage.currentPose = follower.pose();
    }

    // ==================== FIRST FLOWER + HIVE TAG CHECK ====================

    private void doFirstFlowerAndHiveCheck() {
        goToPose(firstFlowerStartPose, false);
        setAxon(SERVO_POS_90, 400);

        goToPose(firstFlowerCollection1, false);
        intakeOnAndSlowMove(firstFlowerCollection2, 2000);

        boolean hiveTagsVisible = isTagVisible(42) || isTagVisible(43) ||
                isTagVisible(44) || isTagVisible(45);

        if (!hiveTagsVisible) {
            goToPose(secondFlowerStartPose2Part2, false);
            setAxon(SERVO_POS_0, 400);
            goToPose(parkPose, false);
            goToPose(parkPose2, false);
        } else {
            goToPose(afterFirstFlowerTurn, false);
            setAxon(SERVO_POS_0, 400);
            shoot(SHOOT_RPM);
            goToPose(parkPose, false);
            goToPose(parkPose2, false);
        }
    }

    // ==================== HELPERS ====================

    private boolean isTagVisible(int tagId) {
        LLResult result = limelight.getLatestResult();
        if (result != null && result.isValid()) {
            List<FiducialResult> tags = result.getFiducialResults();
            if (tags != null) {
                for (FiducialResult tag : tags) {
                    if (tag.getFiducialId() == tagId) return true;
                }
            }
        }
        return false;
    }

    private void intakeOnAndSlowMove(Pose target, long durationMs) {
        intake.setPower(1.0);

        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);
        follower.follow(path);

        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < durationMs) {
            if (!follower.isBusy()) {
                slowFinalDriveTo(target, durationMs - (System.currentTimeMillis() - start));
                break;
            }
            follower.update();
        }

        follower.stop();
        intake.setPower(0);
    }

    private void slowGoToPose(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);
        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();

        slowFinalDriveTo(target, 2500);
        turnToHeading(target.heading(), 600);
    }

    private void setAxon(double position, long holdMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < holdMs) {
            leftIntake.setPosition(position);
            follower.update();
            sleep(50);
        }
    }

    private void shoot(double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();

        while (opModeIsActive() && System.currentTimeMillis() - startMs < SHOOT_DURATION_MS) {
            long elapsed = System.currentTimeMillis() - startMs;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }
            intake.setPower(0.25);
            follower.update();
        }
        stopAll();
    }

    private void goToPose(Pose target, boolean fineTune) {
        goToPose(target, fineTune, true);
    }

    private void goToPose(Pose target, boolean fineTune, boolean doAdjust) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);
        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();

        if (doAdjust) {
            finalDriveTo(target, 600);
            turnToHeading(target.heading(), 400);
            if (fineTune) {
                finalDriveTo(target, 1200);
                turnToHeading(target.heading(), 800);
                sleep(200);
            }
        }
    }

    private void finalDriveTo(Pose target, long maxMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < maxMs) {
            Pose current = follower.pose();
            double dx = target.x() - current.x();
            double dy = target.y() - current.y();
            if (Math.hypot(dx, dy) <= ARRIVE_DISTANCE) break;

            double headingRad = current.heading();
            double forward = dx * Math.cos(headingRad) + dy * Math.sin(headingRad);
            double strafe  = -dx * Math.sin(headingRad) + dy * Math.cos(headingRad);
            double mag = Math.hypot(forward, strafe);
            if (mag > 0.01) {
                double power = FINAL_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe  = (strafe / mag) * 0.20;
            }
            follower.manual(forward, strafe, 0);
            follower.update();
        }
        follower.stop();
    }

    private void slowFinalDriveTo(Pose target, long maxMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < maxMs) {
            Pose current = follower.pose();
            double dx = target.x() - current.x();
            double dy = target.y() - current.y();
            if (Math.hypot(dx, dy) <= ARRIVE_DISTANCE) break;

            double headingRad = current.heading();
            double forward = dx * Math.cos(headingRad) + dy * Math.sin(headingRad);
            double strafe  = -dx * Math.sin(headingRad) + dy * Math.cos(headingRad);
            double mag = Math.hypot(forward, strafe);
            if (mag > 0.01) {
                double power = SLOW_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe  = (strafe / mag) * 0.10;
            }
            follower.manual(forward, strafe, 0);
            follower.update();
        }
        follower.stop();
    }

    private void turnToHeading(double targetHeadingRad, long maxMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < maxMs) {
            double error = wrapAngle(targetHeadingRad - follower.pose().heading());
            if (Math.abs(Math.toDegrees(error)) < HEADING_TOLERANCE) break;
            follower.manual(0, 0, Math.signum(error) * TURN_POWER);
            follower.update();
        }
        follower.stop();
    }

    private double wrapAngle(double angle) {
        while (angle > Math.PI) angle -= 2 * Math.PI;
        while (angle < -Math.PI) angle += 2 * Math.PI;
        return angle;
    }

    private void stopAll() {
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.stop();
    }
}