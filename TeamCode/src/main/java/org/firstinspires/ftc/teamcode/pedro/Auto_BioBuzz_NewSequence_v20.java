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

@Autonomous(name = "Auto_BioBuzz_NewSequence_v20", group = "Autonomous")
public class Auto_BioBuzz_NewSequence_v20 extends LinearOpMode {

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

    // ARM SETTINGS
    private final double SERVO_POS_0 = 0.02;
    private final double SERVO_POS_90 = 0.56;

    // MOVEMENT SETTINGS
    private final double ARRIVE_DISTANCE = 0.6;
    private final double HEADING_TOLERANCE = 1.0;
    private final double FINAL_DRIVE_POWER = 0.12;
    private final double SLOW_DRIVE_POWER = 0.06;
    private final double TURN_POWER = 0.10;

    private final long TAG_SEARCH_TIMEOUT_MS = 12000;

    // ==================== ROUTE POSES ====================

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

    private final Pose returnToStartArea =
            new Pose(52.54, 15.21, Math.toRadians(358.91));

    private final Pose longStraightPose =
            new Pose(-51.79, 15.26, Math.toRadians(0.12));

    private final Pose longStraightTurn =
            new Pose(-51.79, 15.26, Math.toRadians(89.05));

    // New intermediate pose
    private final Pose intermediatePose =
            new Pose(-51.79, 55.89, Math.toRadians(92));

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
                new PIDFCoefficients(
                        LAUNCHER_KP,
                        LAUNCHER_KI,
                        LAUNCHER_KD,
                        LAUNCHER_KF
                )
        );

        launcher.setVelocity(0);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");

        limelight = hardwareMap.get(Limelight3A.class, "limelight");
        limelight.pipelineSwitch(0);
        limelight.start();

        follower = Constants.create(hardwareMap);
        follower.setPose(shootPose);

        telemetry.addLine("Auto_BioBuzz_NewSequence_v20 Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==================== INITIAL TAG CHECK & SHOOT ====================

        telemetry.addLine("Looking for tags 42/45/43/44 for 12 seconds...");
        telemetry.update();

        boolean tagSeen = searchForTags(TAG_SEARCH_TIMEOUT_MS);

        if (tagSeen) {
            telemetry.addLine("Tag seen — shooting");
            telemetry.update();
            shoot(2560);
        } else {
            telemetry.addLine("No tag in 12s — going to park");
            telemetry.update();
            goToPose(parkPose, false);
            stopAll();
            limelight.stop();
            return;
        }

        // ==================== FIRST FLOWER ====================

        goToPose(firstFlowerStartPose, false);

        setAxon(SERVO_POS_90, 400);

        goToPose(firstFlowerCollection1, false);

        intakeOn();
        sleep(2000);
        intakeOff();

        goToPose(firstFlowerCollection2, false);

        // ==================== NEW PATH AFTER FIRST FLOWER ====================

        goToPose(afterFirstFlowerTurn, false);
        shoot(2560);

        goToPose(returnToStartArea, false);

        setAxon(SERVO_POS_0, 400);

        slowGoToPose(longStraightPose);

        goToPose(longStraightTurn, false);
        sleep(2000);

        // New intermediate pose
        goToPose(intermediatePose, false);

        // Go to secondFlowerStartPose2
        goToPose(secondFlowerStartPose2, false);

        setAxon(SERVO_POS_90, 400);

        // ==================== SECOND FLOWER ====================

        goToPose(secondFlowerCollection1, false);

        intakeOn();
        sleep(2000);
        intakeOff();

        goToPose(secondFlowerCollection2, false);

        goToPose(secondFlowerStartPose2Part2, false);

        setAxon(SERVO_POS_0, 400);

        // ==================== PARK ====================

        goToPose(parkPose, false);

        goToPose(parkPose2, false);

        stopAll();
        limelight.stop();

        PoseStorage.currentPose = follower.pose();
    }

    // ==================== SLOW MOVE ====================

    private void slowGoToPose(Pose target) {
        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);

        follower.follow(path);

        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }

        follower.stop();

        slowFinalDriveTo(target, 3000);
        turnToHeading(target.heading(), 800);
    }

    private void slowFinalDriveTo(Pose target, long maxMs) {
        long start = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - start < maxMs) {

            Pose current = follower.pose();

            double dx = target.x() - current.x();
            double dy = target.y() - current.y();

            if (Math.hypot(dx, dy) <= ARRIVE_DISTANCE) break;

            double headingRad = current.heading();

            double forward =
                    dx * Math.cos(headingRad) +
                            dy * Math.sin(headingRad);

            double strafe =
                    -dx * Math.sin(headingRad) +
                            dy * Math.cos(headingRad);

            double mag = Math.hypot(forward, strafe);

            if (mag > 0.01) {
                double power = SLOW_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe = (strafe / mag) * 0.10;
            }

            follower.manual(forward, strafe, 0);
            follower.update();
        }

        follower.stop();
    }

    // ==================== TAG SEARCH ====================

    private boolean searchForTags(long timeoutMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < timeoutMs) {
            LLResult result = limelight.getLatestResult();
            String tagsSeen = "none";

            if (result != null && result.isValid()) {
                List<FiducialResult> tags = result.getFiducialResults();
                if (tags != null && !tags.isEmpty()) {
                    StringBuilder sb = new StringBuilder();
                    for (FiducialResult tag : tags) {
                        int id = tag.getFiducialId();
                        sb.append(id).append(" ");
                        if (id == 42 || id == 45 || id == 43 || id == 44) {
                            telemetry.addData("Found target tag", id);
                            telemetry.update();
                            return true;
                        }
                    }
                    tagsSeen = sb.toString().trim();
                }
            }

            telemetry.addData("Tags seen", tagsSeen);
            telemetry.addData("Time left", (timeoutMs - (System.currentTimeMillis() - start)) / 1000.0);
            telemetry.update();

            follower.update();
            sleep(50);
        }
        return false;
    }

    private void intakeOn() {
        intake.setPower(1.0);
    }

    private void intakeOff() {
        intake.setPower(0);
    }

    private void setAxon(double position, long holdMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() &&
                System.currentTimeMillis() - start < holdMs) {
            leftIntake.setPosition(position);
            follower.update();
            sleep(50);
        }
    }

    private void shoot(double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - startMs < SHOOT_DURATION_MS) {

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

        while (opModeIsActive() &&
                System.currentTimeMillis() - start < maxMs) {

            Pose current = follower.pose();

            double dx = target.x() - current.x();
            double dy = target.y() - current.y();

            if (Math.hypot(dx, dy) <= ARRIVE_DISTANCE) break;

            double headingRad = current.heading();

            double forward =
                    dx * Math.cos(headingRad) +
                            dy * Math.sin(headingRad);

            double strafe =
                    -dx * Math.sin(headingRad) +
                            dy * Math.cos(headingRad);

            double mag = Math.hypot(forward, strafe);

            if (mag > 0.01) {
                double power = FINAL_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe = (strafe / mag) * 0.20;
            }

            follower.manual(forward, strafe, 0);
            follower.update();
        }

        follower.stop();
    }

    private void turnToHeading(double targetHeadingRad, long maxMs) {
        long start = System.currentTimeMillis();

        while (opModeIsActive() &&
                System.currentTimeMillis() - start < maxMs) {

            double error =
                    wrapAngle(targetHeadingRad - follower.pose().heading());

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
        if (windmillCR != null) {
            windmillCR.setPower(0);
        }
        intake.setPower(0);
        follower.stop();
    }
}