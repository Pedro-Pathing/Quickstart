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
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;

import java.util.ArrayList;

@Autonomous(name = "Auto_BioBuzz_Major", group = "Autonomous")
public class Auto_BioBuzz_Major extends LinearOpMode {

    private Follower follower;
    private DcMotor intake;
    private DcMotorEx launcher;
    private CRServo windmillCR;
    private Servo leftIntake;
    private VoltageSensor voltageSensor;

    public final double START_RPM = 2400;
    public final double SHOOT_SPOT_RPM = 2410;
    public final double TICKS_PER_REV = 28;

    public final double LAUNCHER_KP = 26.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 13.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 3000;

    public final double ARRIVE_DISTANCE = 0.6;
    public final double HEADING_TOLERANCE = 1.0;
    public final double FINAL_DRIVE_POWER = 0.12;
    public final double TURN_POWER = 0.10;

    private final double SERVO_POS_0  = 0.02;
    private final double SERVO_POS_90 = 0.56;

    private final Pose startPose         = new Pose(-92.73, 13.05, Math.toRadians(181.41));
    private final Pose gardenPose1       = new Pose(-74.31, 89.52, Math.toRadians(180.99));
    private final Pose gardenPose2       = new Pose(-93.15, 89.55, Math.toRadians(180.92));
    private final Pose gardenPose3       = new Pose(-93.15, 86.53, Math.toRadians(180.92));

    private final Pose middlePose        = new Pose(-48.521, 54.14, Math.toRadians(0.0));
    private final Pose avoidHive         = new Pose(52.20, 54.41, Math.toRadians(0.0));

    private final Pose avoidHive2         = new Pose(52.20, 54.41, Math.toRadians(0.0));

    private final Pose shootSpot         = new Pose(73.15, 53.59, Math.toRadians(34.00));
    private final Pose flowerCollection  = new Pose(82.72, 33.58, Math.toRadians(358.36));
    private final Pose flowerCollection2 = new Pose(82.72, 38.01, Math.toRadians(358.36));
    private final Pose parkSpot1         = new Pose(55.78, 33.23, Math.toRadians(358.95));
  //  private final Pose parkSpot2         = new Pose(22.78, 43.18, Math.toRadians(358.95));
   // private final Pose parkSpot3         = new Pose(22.78, 43.18, Math.toRadians(90.89));
   // private final Pose parkFinalSpot     = new Pose(22.78, 86.18, Math.toRadians(90.89));

    private final Pose parkSpot2         = new Pose(14.26, 54.65, Math.toRadians(1.48));
    private final Pose parkSpot3         = new Pose(14.26, 54.65, Math.toRadians(54.62));
    private final Pose parkFinalSpot     = new Pose(26.37, 84.18, Math.toRadians(90.89));
    private double startVoltage = 0;
    private long autoStartMs = 0;
    private final ArrayList<String> log = new ArrayList<>();

    @Override
    public void runOpMode() {
        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        leftIntake = hardwareMap.get(Servo.class, "leftintake");
        leftIntake.setPosition(SERVO_POS_0);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");

        voltageSensor = hardwareMap.voltageSensor.iterator().next();
        startVoltage = voltageSensor.getVoltage();

        follower = Constants.create(hardwareMap);
        follower.setPose(startPose);

        waitForStart();
        autoStartMs = System.currentTimeMillis();
        logPose("START");

        // Shoot at start
        shoot(SHOOT_DURATION_MS, START_RPM);
        log("Shoot at start");

        // Garden sequence
        goToPose(gardenPose1, false);
        logPose("Garden 1");
        intake.setPower(1.0);

        goToPose(gardenPose2, false);
        logPose("Garden 2");
        sleepTracked(500, "sleep after Garden 2");

        goToPose(gardenPose3, false);
        logPose("Garden 3");
        sleepTracked(500, "sleep after Garden 3");
        intake.setPower(0);

        // Directly to middle
        goToPose(middlePose, false);
        logPose("Middle");

        goBezier180ToAvoidHive();
        logPose("Avoid Hive");

        goToPose(shootSpot, true);
        logPose("Shoot Spot #1");
        shoot2(SHOOT_DURATION_MS, SHOOT_SPOT_RPM);
        leftIntake.setPosition(SERVO_POS_90);
        log("Shoot #1");

        goToPose(parkSpot1, false);
        logPose("Park Spot 1");

        goToPose(flowerCollection, false);
        logPose("Flower 1");
        intake.setPower(1.0);
        sleepTracked(600, "sleep after Flower 1");

        goToPose(flowerCollection2, false);
        logPose("Flower 2");
        intake.setPower(1.0);
        sleepTracked(1000, "sleep after Flower 2");

        goToPose(shootSpot, true);
        logPose("Shoot Spot #2");
        shoot2(SHOOT_DURATION_MS, SHOOT_SPOT_RPM);
        log("Shoot #2");

        setAxon(SERVO_POS_0, 400);
        log("Axon to 0.02");
        intake.setPower(0);

        goToPose(avoidHive2, false);
        logPose("Avoid Hive (before park)");

       // New park sequence: parkSpot1 → parkSpot2 → parkSpot3 (turn) → parkFinalSpot
        //goToPose(parkSpot2, false);
      // logPose("Park Spot 1");

        goToPose(parkSpot3, false);
        logPose("Park Spot 2");

       // goToPose(parkSpot3, false);  // turn in place
       // logPose("Park Spot 3 (turn)");

        goToPose(parkFinalSpot, false, false);
        logPose("Park Final");

        // End
        follower.stop();
        follower.update();
        stopAll();
        PoseStorage.currentPose = follower.pose();

        double endVoltage = voltageSensor.getVoltage();
        long totalMs = System.currentTimeMillis() - autoStartMs;

        telemetry.clearAll();
        telemetry.addLine("========== AUTO SUMMARY ==========");
        telemetry.addData("Total time", "%.1f s", totalMs / 1000.0);
        telemetry.addData("Voltage used", "%.3f V", startVoltage - endVoltage);
        telemetry.addLine("----------------------------------");
        for (String line : log) telemetry.addLine(line);
        telemetry.addLine("========== END SUMMARY ==========");
        telemetry.update();

        sleep(8000);
        stopAll();
    }

    private void goBezier180ToAvoidHive() {
        //leftIntake.setPosition(SERVO_POS_90);

        Path path = line(middlePose, avoidHive).linear(middlePose, avoidHive);

        follower.follow(path);
        while (opModeIsActive() && follower.isBusy()) {
            follower.update();
        }
        follower.stop();
    }

    private void logPose(String label) {
        Pose p = follower.pose();
        long t = System.currentTimeMillis() - autoStartMs;
        String msg = String.format("[%5.1fs] %-18s  X=%7.2f  Y=%7.2f  H=%6.1f°",
                t / 1000.0, label, p.x(), p.y(), Math.toDegrees(p.heading()));
        log.add(msg);
        telemetry.clearAll();
        telemetry.addLine(msg);
        telemetry.update();
    }

    private void log(String text) {
        long t = System.currentTimeMillis() - autoStartMs;
        String msg = String.format("[%5.1fs] %s", t / 1000.0, text);
        log.add(msg);
        telemetry.addLine(msg);
        telemetry.update();
    }

    private void sleepTracked(long ms, String label) {
        long start = System.currentTimeMillis();
        sleep(ms);
        long actual = System.currentTimeMillis() - start;
        log(label + " (planned " + ms + " ms, actual " + actual + " ms)");
    }

    private void setAxon(double position, long holdMs) {
        long start = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - start < holdMs) {
            leftIntake.setPosition(position);
            follower.update();
            sleep(50);
        }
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
                double power = (Math.hypot(dx, dy) < 0.6) ? FINAL_DRIVE_POWER * 0.5 : FINAL_DRIVE_POWER;
                forward = (forward / mag) * power;
                strafe  = (strafe / mag) * 0.20;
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
        stopAll();
    }

    private void shoot2(long durationMs, double rpm) {
        double tps = rpm * TICKS_PER_REV / 60.0;
        long startMs = System.currentTimeMillis();
        while (opModeIsActive() && System.currentTimeMillis() - startMs < durationMs) {
            long elapsed = System.currentTimeMillis() - startMs;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.25);
            }
            intake.setPower(0.25);
            follower.update();
        }
        stopAll();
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