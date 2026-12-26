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

@Autonomous(name = "Auto_BioBuzz_NewSequence_v21", group = "Autonomous")
public class Auto_BioBuzz_NewSequence_v21 extends LinearOpMode {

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

    private final long TAG_SEARCH_TIMEOUT_MS = 15000;   // 15 seconds

    // ==================== ROUTE POSES ====================

    private final Pose shootPose =
            new Pose(90, 19, Math.toRadians(360));

    private final Pose firstFlowerStartPose =
            new Pose(55.78, 33.23, Math.toRadians(360));

    private final Pose firstFlowerCollection1 =
            new Pose(82.72, 33.58, Math.toRadians(358.36));

    private final Pose firstFlowerCollection2 =
            new Pose(82.72, 38.01, Math.toRadians(358.36));

    private final Pose returnToStartArea =
            new Pose(52.54, 15.21, Math.toRadians(358.91));

    private final Pose longStraightPose =
            new Pose(-51.79, 15.26, Math.toRadians(0.12));

    private final Pose longStraightTurn =
            new Pose(-51.79, 15.26, Math.toRadians(89.05));

    private final Pose intermediatePose =
            new Pose(-51.79, 55.89, Math.toRadians(92));

    private final Pose shootPlace2 =
            new Pose(-75.55, 49.61, Math.toRadians(146.68));

    private final Pose secondFlowerStartPose2 =
            new Pose(-34.41, 77.39, Math.toRadians(90));

    private final Pose secondFlowerCollection1 =
            new Pose(-34.25, 83.21, Math.toRadians(90.11));

    private final Pose secondFlowerCollection2 =
            new Pose(-38.61, 83.21, Math.toRadians(90.11));

    private final Pose secondFlowerStartPose2Part2 =
            new Pose(-38.56, 54.46, Math.toRadians(88.97));
    private final Pose secondFlowerStartPose2Part3 =
            new Pose(-38.56, 54.46, Math.toRadians(88.97));

    private final Pose parkPose =
            new Pose(81.53, 54.06, Math.toRadians(90));

    private final Pose parkPose2 =
            new Pose(81.16, 83.75, Math.toRadians(89.70));

    private final Pose parkSpot1         = new Pose(55.78, 33.23, Math.toRadians(358.95));
    private final Pose parkFinalSpot     = new Pose(22.78, 86.18, Math.toRadians(90.89));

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
        follower.setPose(shootPose);

        telemetry.addLine("Auto_BioBuzz_NewSequence_v21 Ready");
        telemetry.update();

        waitForStart();

        if (isStopRequested()) return;

        // ==================== INITIAL TAG CHECK ====================

        telemetry.addLine("Looking for tags 42/43/44/45 for 15 seconds...");
        telemetry.update();

        boolean tagSeen = searchForTags(TAG_SEARCH_TIMEOUT_MS);

        if (tagSeen) {
            // ==================== BRANCH: TAGS VISIBLE ====================
            telemetry.addLine("Tag seen — shooting then first flower");
            telemetry.update();

            shoot(SHOOT_RPM);

            goToPose(firstFlowerStartPose, false);

            // Bring left intake down
            setAxon(SERVO_POS_90, 400);

            // Go to firstFlowerCollection1
            goToPose(firstFlowerCollection1, false);

            // Intake on for 2 seconds while slowly moving to firstFlowerCollection2
            intakeOnAndSlowMove(firstFlowerCollection2, 2000);

            // Go to secondFlowerStartPose2Part2
            goToPose(secondFlowerStartPose2Part2, false);

            // Close arm to 0.02
            setAxon(SERVO_POS_0, 400);

            // Park
            goToPose(parkPose, false);
            goToPose(parkPose2, false);

        } else {
            // ==================== BRANCH: TAGS NOT VISIBLE ====================
            telemetry.addLine("No tag in 15s — alternate path");
            telemetry.update();

            goToPose(returnToStartArea, false);
            goToPose(longStraightPose, false);
            goToPose(longStraightTurn, false);
            goToPose(intermediatePose, false);

            // Go to shoot place 2 and shoot
            goToPose(shootPlace2, false);
            shoot(SHOOT_RPM);

            // Second flower collection
            goToPose(secondFlowerStartPose2, false);

            // Open arm
            setAxon(SERVO_POS_90, 400);

            goToPose(secondFlowerCollection1, false);

            // Intake on for 2 seconds while slowly moving to secondFlowerCollection2
            intakeOnAndSlowMove(secondFlowerCollection2, 2000);

            goToPose(secondFlowerStartPose2Part2, false);

            // Close arm to 0.02
            setAxon(SERVO_POS_0, 400);

            // Park
            goToPose(parkPose, false);
            goToPose(parkPose2, false);
        }

        stopAll();
        limelight.stop();

        PoseStorage.currentPose = follower.pose();
    }

    // ==================== INTAKE + SLOW MOVE ====================

    private void intakeOnAndSlowMove(Pose target, long durationMs) {
        intake.setPower(1.0);

        Pose current = follower.pose();
        Path path = line(current, target).linear(current, target);
        follower.follow(path);

        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < durationMs) {
            if (!follower.isBusy()) {
                // If path finished early, do a slow final drive for the remaining time
                slowFinalDriveTo(target, durationMs - (System.currentTimeMillis() - start));
                break;
            }
            follower.update();
        }

        follower.stop();
        intake.setPower(0);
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
                        if (id == 42 || id == 43 || id == 44 || id == 45) {
                            telemetry.addData("Found target tag", id);
                            telemetry.update();
                            return true;
                        }
                    }
                    tagsSeen = sb.toString().trim();
                }
            }

            telemetry.addData("Tags seen", tagsSeen);
            telemetry.addData("Time left", String.format("%.1f", (timeoutMs - (System.currentTimeMillis() - start)) / 1000.0));
            telemetry.update();

            follower.update();
            sleep(50);
        }
        return false;
    }

    // ==================== ARM ====================

    private void setAxon(double position, long holdMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < holdMs) {
            leftIntake.setPosition(position);
            follower.update();
            sleep(50);
        }
    }

    // ==================== SHOOTER ====================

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

    // ==================== MOVEMENT ====================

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

    // ==================== STOP ====================

    private void stopAll() {
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.stop();
    }
}