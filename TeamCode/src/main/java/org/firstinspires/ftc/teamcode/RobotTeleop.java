package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Standard Robot TeleOp for FTC using Pedro Pathing 3.
 * Handles robot driving, shooter motor control, intake, rapid fire sequences,
 * and voltage-based pollen tracking.
 */
@TeleOp(name = "RobotTeleop", group = "Competition")
public class RobotTeleop extends OpMode {

    // Enable detailed Driver Station telemetry for this OpMode when debugging.
    private static final boolean ENABLE_DEBUG_TELEMETRY = false;

    private Timer timer;
    private Timer rapidTimer;
    private Timer shootIntervalTimer;

    private Follower follower;
    private Robot robot;
    private TeleOpPowerMonitor powerMonitor;

    // Enable for diagnostic drives to save a CSV in FIRST/data/power-logs.
    private static final boolean ENABLE_POWER_LOGGING = false;
    private static final double DEAD_ZONE = 0.1;
    private static final int RPM_TRIM_STEP = 10;
    private boolean isRapidFireOn = false;
    private boolean oldGamepad2LeftStickButton;
    private boolean oldGamepad2RightStickButton;
    private FlowerArm flowerArm;

    @Override
    public void init() {
        timer = new Timer();
        rapidTimer = new Timer();
        shootIntervalTimer = new Timer();

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        // Alliance preselection
        if (gamepad1.y) {
            Robot.updateAlliance("BLUE");
        } else if (gamepad1.x) {
            Robot.updateAlliance("RED");
        }

        robot = new Robot(hardwareMap, telemetry);
        flowerArm = new FlowerArm(hardwareMap);
        if (ENABLE_POWER_LOGGING) {
            powerMonitor = new TeleOpPowerMonitor(hardwareMap, flowerArm);
        }

        telemetry.addData("Alliance", Robot.currentAlliance);
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
        if (powerMonitor != null) powerMonitor.start();
    }

    @Override
    public void loop() {
        // ------------------ ALLIANCE TOGGLE (IF CHANGED DURING RUN) ------------------
        if (gamepad1.y) {
            Robot.updateAlliance("BLUE");
        } else if (gamepad1.x) {
            Robot.updateAlliance("RED");
        }

        // ------------------ DRIVETRAIN (PEDRO 3 MANUAL DRIVE) ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;

        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        // In Pedro 3, manual drive powers are fed directly to follower.manual()
        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        // ------------------ POLLEN TRACKER ------------------
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.pollenTracker.update(drivetrainMagnitude);

        // Alert drivers when reaching maximum capacity (4/4 pollen)
        if (robot.pollenTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        // Reset estimated pollen count (Back on Gamepad 2)
        if (gamepad2.back) {
            robot.pollenTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        if (gamepad2.dpad_up) {
            flowerArm.home();
        } else if (gamepad2.dpad_down) {
            flowerArm.lower();
        }
        flowerArm.update();

        // ------------------ SHOOTER CONTROLS ------------------
        if (gamepad2.x) {
            robot.shooter.startFarShoot();
        } else if (gamepad2.b && !isRapidFireOn) {
            robot.shooter.startCloseShoot();
        } else if (gamepad2.left_bumper) {
            robot.shooter.stopShoot();
        }

        // Press Gamepad 2 stick buttons once per 10 RPM adjustment.
        if (gamepad2.right_stick_button && !oldGamepad2RightStickButton) {
            robot.shooter.setRPM(robot.shooter.getCurrentRPM() + RPM_TRIM_STEP);
        } else if (gamepad2.left_stick_button && !oldGamepad2LeftStickButton) {
            robot.shooter.setRPM(Math.max(0, robot.shooter.getCurrentRPM() - RPM_TRIM_STEP));
        }
        oldGamepad2LeftStickButton = gamepad2.left_stick_button;
        oldGamepad2RightStickButton = gamepad2.right_stick_button;

        // ------------------ TURRET CONTROLS ------------------
        // Hold Cross or Triangle to rotate in separate directions; stops on release
        if (gamepad2.dpad_left && !gamepad2.dpad_right) {
            robot.turret.turnClockwise();
        } else if (gamepad2.dpad_right && !gamepad2.dpad_left) {
            robot.turret.turnCounterClockwise();
        } else {
            robot.turret.stop();
        }

        // ------------------ GATE CONTROLS ------------------
        if (gamepad2.right_bumper) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }

        // ------------------ RAPID FIRE ------------------
        // Mid-Range Rapid Fire (gamepad2.y)
        if (gamepad2.y && !isRapidFireOn) {
            isRapidFireOn = true;
            robot.shooter.startMidShoot();
            rapidTimer.reset();
            shootIntervalTimer.reset();
        }

        // ------------------ INTAKE & FEEDER CONTROLS ------------------
        if (isRapidFireOn) {
            robot.intake.shootArtifacts();
            if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                robot.pollenTracker.removePollen();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);

            if (rapidTimer.milliseconds() >= 5750) {
                robot.shooter.stopFlyWheel();
                robot.intake.intakeStop();
                robot.pollenTracker.clear();
                isRapidFireOn = false;
            }
        } else if (gamepad2.right_bumper) {
            // Manual Shooting Feed (Right Bumper): wait for flywheel speed before feeding.
            if (robot.shooter.reachedSpeed()) {
                robot.intake.shootArtifacts();
                if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                    robot.pollenTracker.removePollen();
                    shootIntervalTimer.reset();
                }
                gamepad1.rumble(500);
                gamepad2.rumble(500);
            } else {
                robot.intake.stopIntake();
            }
        } else if (gamepad2.right_trigger > 0.1) {
            // Forward intake (Right Trigger or Left Bumper)
            robot.intake.startIntakeOnly();
        } else if (gamepad2.left_trigger > 0.1) {
            // Reverse intake (Left Trigger)
            robot.intake.startReverseIntake();
        } else {
            // Idle: stop intake
            robot.intake.stopIntake();
        }

        // ------------------ TELEMETRY ------------------
        robot.shooter.shooterLightUpdate();
        robot.pollenTracker.addTelemetry(telemetry);
        telemetry.addData("Alliance", Robot.currentAlliance);
        int shooterTarget = robot.shooter.getCurrentRPM();
        telemetry.addData("Shooter", shooterTarget == 0 ? "OFF"
                : robot.shooter.reachedSpeed() ? "READY" : "SPINNING UP");
        double shooterVelocity = ENABLE_DEBUG_TELEMETRY || powerMonitor != null
                ? robot.shooter.getVelocity() : Double.NaN;
        if (powerMonitor != null) {
            powerMonitor.sample(shooterTarget, shooterVelocity);
            telemetry.addData("Power log", powerMonitor.status());
        }
        if (ENABLE_DEBUG_TELEMETRY) {
            telemetry.addData("Shooter Speed", "target=%d | actual=%.1f", shooterTarget, shooterVelocity);
            telemetry.addData("RPM Trim", "G2 L-stick -10 | R-stick +10");
            flowerArm.addTelemetry(telemetry);
            telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
            telemetry.addData("Rapid Fire Active", isRapidFireOn);
            telemetry.addData("Turret", "power=%.2f | position=%d", robot.turret.getPower(), robot.turret.getCurrentPosition());
            Pose pose = follower.pose();
            telemetry.addData("Goal Distance", "%.1f in", robot.getDistanceFromGoal(follower));
            telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        }
        telemetry.update();
    }

    @Override
    public void stop() {
        try {
            if (flowerArm != null) flowerArm.stop();
            robot.shooter.stopShoot();
            robot.intake.stopIntake();
            robot.turret.stop();
            robot.pollenTracker.clear();
            robot.gate.close();
        } finally {
            if (powerMonitor != null) powerMonitor.stop();
        }
    }
}
