package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Shooter lookup-table tuner. Drive anywhere on the field with the turret automatically aimed at
 * the selected goal, dial the flywheel RPM until shots go in, then record the (distance, RPM)
 * pair and add it to SHOOTER_LUT in Shooter.java. Everything is on Gamepad 1.
 *
 * Gamepad 1:
 *   Left stick / Right stick : drive / turn (same as teleop)
 *   LT (hold)                : slow mode
 *   A / B / X / Y            : track Red 1 / Blue 1 / Red 2 / Blue 2 goal
 *   D-Pad Up / Down          : flywheel target RPM +10 / -10 (default 1475)
 *   RT (hold)                : intake
 *   RB (hold)                : shoot (opens the gate and feeds balls)
 *   LB                       : toggle flywheel on / off
 *   Start                    : record the current distance + RPM (shown in telemetry and logcat, tag "LutTuner")
 *   Back                     : re-zero the turret angle (turret must be pointing straight forward)
 *
 * Turret tracking uses the same logic and conventions as TurretTrackerTeleop.
 */
@TeleOp(name = "LookupTableTuner", group = "Test")
public class LookupTableTunerTeleop extends OpMode {

    private static final String TAG = "LutTuner";

    // ------------------ START POSE / GOALS (same as TurretTrackerTeleop) ------------------
    private static final double START_X = 56;
    private static final double START_Y = 8;
    private static final double START_HEADING_DEG = 90;

    private static final double[] RED_1 = {57, 118, 180};
    private static final double[] BLUE_1 = {84, 51, 180};
    private static final double[] RED_2 = {57, 92, 0};
    private static final double[] BLUE_2 = {85, 87, 0};

    // ------------------ TURRET (same as TurretTrackerTeleop) ------------------
    private static final String ENCODER_NAME = "turretEncoder";
    private static final double ENCODER_PER_TURRET = 2.75;
    private static final double ENCODER_DIRECTION = 1.0;
    private static final double TURRET_LIMIT_DEG = 170;
    private static final double TURRET_KP = 0.02;
    private static final double TURRET_MAX_POWER = 0.6;
    private static final double TURRET_DEADBAND_DEG = 1.0;
    private static final double MOTOR_DIRECTION = -1.0;

    // ------------------ DRIVE / SHOOTER ------------------
    private static final double DEAD_ZONE = 0.1;
    private static final int DEFAULT_RPM = 1475;
    private static final int RPM_STEP = 10;

    private Follower follower;
    private Robot robot;
    private AnalogInput turretEncoder;

    private int targetRpm = DEFAULT_RPM;
    private boolean flywheelOn = true;
    private boolean lastUp, lastDown, lastLb, lastStart;

    // Goal
    private String goalName = "Red 1";
    private double goalX = RED_1[0];
    private double goalY = RED_1[1];

    // Turret encoder tracking
    private double lastEncoderDeg, unwrappedEncoderDeg, zeroEncoderDeg;
    private double turretDeg = 0;
    private double targetTurretDeg = 0;

    private final List<String> recorded = new ArrayList<>();

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(START_X, START_Y, Math.toRadians(START_HEADING_DEG)));

        robot = new Robot(hardwareMap, telemetry);

        turretEncoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        lastEncoderDeg = readEncoderDegrees();
        unwrappedEncoderDeg = lastEncoderDeg;
        zeroEncoderDeg = unwrappedEncoderDeg;

        selectGoal("Red 1", "RED", RED_1);

        telemetry.addLine("LookupTableTuner Initialized");
        telemetry.addLine("Point the turret straight forward now (Back re-zeroes)");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ------------------ GOAL SELECTION ------------------
        if (gamepad1.a) {
            selectGoal("Red 1", "RED", RED_1);
        } else if (gamepad1.b) {
            selectGoal("Blue 1", "BLUE", BLUE_1);
        } else if (gamepad1.x) {
            selectGoal("Red 2", "RED", RED_2);
        } else if (gamepad1.y) {
            selectGoal("Blue 2", "BLUE", BLUE_2);
        }

        // ------------------ DRIVETRAIN ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.left_trigger > 0.5 ? 0.25 : 1.0;

        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        Pose pose = follower.pose();
        double distance = Math.hypot(goalX - pose.x(), goalY - pose.y());

        // ------------------ TURRET TRACKING ------------------
        updateTurretAngle();
        if (gamepad1.back) {
            zeroEncoderDeg = unwrappedEncoderDeg;
            turretDeg = 0;
        }
        trackGoal(pose);

        // ------------------ FLYWHEEL RPM ------------------
        if (gamepad1.dpad_up && !lastUp) targetRpm += RPM_STEP;
        if (gamepad1.dpad_down && !lastDown) targetRpm = Math.max(0, targetRpm - RPM_STEP);
        if (gamepad1.left_bumper && !lastLb) flywheelOn = !flywheelOn;
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLb = gamepad1.left_bumper;

        if (flywheelOn) {
            robot.shooter.setRPM(targetRpm);
        } else {
            robot.shooter.stopShoot();
        }

        // ------------------ GATE / INTAKE / SHOOT ------------------
        if (gamepad1.right_bumper) {
            robot.gate.open();
            robot.intake.shootArtifacts();
        } else {
            robot.gate.close();
            if (gamepad1.right_trigger > 0.1) {
                robot.intake.startIntakeOnly();
            } else {
                robot.intake.stopIntake();
            }
        }

        // ------------------ RECORD ------------------
        if (gamepad1.start && !lastStart) {
            String entry = String.format(Locale.US, "SHOOTER_LUT.put(%.1f, %d.0); // %s from (%.1f, %.1f)",
                    distance, targetRpm, goalName, pose.x(), pose.y());
            recorded.add(entry);
            Log.i(TAG, entry);
        }
        lastStart = gamepad1.start;

        // ------------------ TELEMETRY ------------------
        telemetry.addData("Flywheel", "%.0f / %d RPM%s", robot.shooter.shooterMotor.getVelocity(), targetRpm,
                flywheelOn ? "" : " (OFF)");
        telemetry.addData("Robot", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        telemetry.addData("Turret Angle / Target", "%.1f° / %.1f°", turretDeg, targetTurretDeg);
        telemetry.addData("Goal", "%s (%.0f, %.0f)", goalName, goalX, goalY);
        telemetry.addData("Goal Distance", "%.1f in", distance);
        telemetry.addLine("--- recorded (Start) ---");
        for (String entry : recorded) {
            telemetry.addLine(entry);
        }
        telemetry.update();
    }

    /** Aims the turret at the goal, staying inside +/- TURRET_LIMIT_DEG. */
    private void trackGoal(Pose pose) {
        double fieldAngle = Math.toDegrees(Math.atan2(goalY - pose.y(), goalX - pose.x()));
        double wanted = normalizeDegrees(fieldAngle - Math.toDegrees(pose.heading()));
        targetTurretDeg = Math.max(-TURRET_LIMIT_DEG, Math.min(TURRET_LIMIT_DEG, wanted));

        double error = targetTurretDeg - turretDeg;
        if (Math.abs(error) <= TURRET_DEADBAND_DEG) {
            robot.turret.stop();
            return;
        }
        double power = Math.max(-TURRET_MAX_POWER, Math.min(TURRET_MAX_POWER, TURRET_KP * error));
        robot.turret.turn(MOTOR_DIRECTION * power);
    }

    private void updateTurretAngle() {
        double encoderDeg = readEncoderDegrees();
        double delta = encoderDeg - lastEncoderDeg;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = encoderDeg;
        turretDeg = ENCODER_DIRECTION * (unwrappedEncoderDeg - zeroEncoderDeg) / ENCODER_PER_TURRET;
    }

    private double readEncoderDegrees() {
        return turretEncoder.getVoltage() / turretEncoder.getMaxVoltage() * 360.0;
    }

    private void selectGoal(String name, String alliance, double[] goal) {
        goalName = name;
        goalX = goal[0];
        goalY = goal[1];
        Robot.updateAlliance(alliance);
        Robot.current_goal_x = (int) Math.round(goalX);
        Robot.current_goal_y = (int) Math.round(goalY);
    }

    private static double normalizeDegrees(double degrees) {
        while (degrees > 180) degrees -= 360;
        while (degrees <= -180) degrees += 360;
        return degrees;
    }

    @Override
    public void stop() {
        robot.shooter.stopShoot();
        robot.intake.stopIntake();
        robot.turret.stop();
        robot.gate.close();
    }
}
