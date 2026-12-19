package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;
import org.firstinspires.ftc.teamcode.pedro.ScaledDrivetrain;

/**
 * Standard Robot TeleOp for FTC using Pedro Pathing 3.
 * Handles driving, zone-gated turret aim, shooter presets, intake, and pollen tracking.
 * G1 A (Cross) sets the standalone field pose. Back calibrates forward zero during INIT only.
 * G2 Y (Triangle) sets the current turret position as forward for this run with tracking off.
 * G1 D-pad Up/Down changes flywheel speed by 25 and D-pad Left/Right trims vision aim.
 * G2 Start centers the turret. G2 B toggles the distance-based (lookup table) shooter.
 * G2 RB shoots once the flywheel is at speed; G2 LB rapid-fires with no speed check.
 * G2 X (Square) toggles turret tracking. While tracking is off, G2 D-pad Left/Right turns the
 * turret 10° per press.
 */
@TeleOp(name = "RobotTeleop", group = "Competition")
public class RobotTeleop extends OpMode {

    // Enable detailed Driver Station telemetry for this OpMode when debugging.
    private static final boolean ENABLE_DEBUG_TELEMETRY = false;
    private static final boolean ENABLE_FLOWER_ARM_DEBUG_TELEMETRY = false;

    private Timer timer;
    private Timer shootIntervalTimer;

    private Follower follower;
    private GoBildaPinpointDriver pinpoint;
    private TurretTracker turretTracker;
    private boolean autoAimAvailable;
    private boolean awaitingInitialPinpointPose;
    private boolean autoAim = true;
    private String forwardResetStatus;
    private Robot robot;
    private TeleOpPowerMonitor powerMonitor;

    // Enable for diagnostic drives to save a CSV in FIRST/data/power-logs.
    private static final boolean ENABLE_POWER_LOGGING = false;
    private static final double DEAD_ZONE = 0.1;
    private static final int RPM_TRIM_STEP = 10;
    private static final int DPAD_RPM_STEP = 25;
    private static final double MANUAL_TURRET_STEP_DEG = 10.0;
    private static final double MAX_DRIVE_POWER = 0.9;  // cap on every drive wheel in TeleOp
    private static final double AIM_TRIM_STEP_DEG = 0.5;
    private static final Pose STANDALONE_START_POSE = new Pose(56.0, 8.0, Math.toRadians(90.0));
    private boolean manualFeedReady;
    private int teleopRpm = Shooter.TELEOP_RPM;  // lookup-table fallback speed (no pose yet)
    private boolean lutShooterOn;                // G2 B: flywheel follows SHOOTER_LUT by goal distance
    private boolean oldGamepad2LeftStickButton;
    private boolean oldGamepad2RightStickButton;
    private FlowerArm flowerArm;

    @Override
    public void init() {
        timer = new Timer();
        shootIntervalTimer = new Timer();

        readAllianceSelection();
        ScaledDrivetrain drivetrain = new ScaledDrivetrain(Constants.createDrivetrain(hardwareMap));
        drivetrain.setMaxPower(MAX_DRIVE_POWER);
        follower = new Follower(Constants.createLocalizer(hardwareMap), drivetrain, Constants.createAlgorithm());
        pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.pinpointConfig.name.get());
        Pose autoPose = Robot.lastKnownPose;
        autoAimAvailable = PinpointHiveTracker.hasFieldPose(autoPose);
        awaitingInitialPinpointPose = autoAimAvailable;
        follower.setPose(autoAimAvailable ? autoPose : Pose.zero());

        robot = new Robot(hardwareMap, telemetry);
        double initialTurretAngle = PinpointHiveTracker.hasPose(autoPose)
                ? Robot.lastKnownTurretAngleDeg : Double.NaN;
        turretTracker = new TurretTracker(robot, initialTurretAngle);
        flowerArm = new FlowerArm(hardwareMap);
        if (ENABLE_POWER_LOGGING) {
            powerMonitor = new TeleOpPowerMonitor(hardwareMap, flowerArm);
        }

        telemetry.addData("Alliance", Robot.currentAlliance);
        telemetry.update();
    }

    @Override
    public void init_loop() {
        readAllianceSelection();
        handleStandalonePoseButton();
        if (gamepad1.backWasPressed()) {
            turretTracker.zeroTurretEncoder();
        }
        telemetry.addData("Alliance", Robot.currentAlliance);
        Pose startPose = follower.pose();
        telemetry.addData("Starting pose", "(%.1f, %.1f, %.0f°)%s", startPose.x(), startPose.y(),
                Math.toDegrees(startPose.heading()), autoAimAvailable ? "" : " | NO FIELD START");
        telemetry.addData("G1 A / Cross", "Set pose to (%.0f, %.0f, %.0f°)",
                STANDALONE_START_POSE.x(), STANDALONE_START_POSE.y(),
                Math.toDegrees(STANDALONE_START_POSE.heading()));
        if (ENABLE_FLOWER_ARM_DEBUG_TELEMETRY || ENABLE_DEBUG_TELEMETRY) {
            flowerArm.addTelemetry(telemetry);
        }
        telemetry.update();
    }

    @Override
    public void start() {
        // Arm commands start at Play. Discard any button edges recorded during INIT.
        gamepad2.dpadUpWasPressed();
        gamepad2.dpadDownWasPressed();
        gamepad1.dpadUpWasPressed();
        gamepad1.dpadDownWasPressed();
        gamepad2.yWasPressed();
        gamepad2.bWasPressed();
        gamepad2.xWasPressed();
        gamepad2.dpadLeftWasPressed();
        gamepad2.dpadRightWasPressed();
        timer.reset();
        if (powerMonitor != null) powerMonitor.start();
    }

    @Override
    public void loop() {
        readAllianceSelection();
        handleStandalonePoseButton();

        // ------------------ DRIVETRAIN (PEDRO 3 MANUAL DRIVE) ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;

        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        // In Pedro 3, manual drive powers are fed directly to follower.manual()
        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();
        updateTurret();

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
        boolean armUpPressed = gamepad2.dpadUpWasPressed();
        boolean armDownPressed = gamepad2.dpadDownWasPressed();
        if (armUpPressed) {
            flowerArm.home();
        } else if (armDownPressed) {
            flowerArm.lower();
        }
        flowerArm.update();

        // ------------------ SHOOTER CONTROLS ------------------
        // G1 D-pad Up/Down: flywheel speed +/-25, applied right away if it's spinning
        if (gamepad1.dpadUpWasPressed()) {
            teleopRpm += DPAD_RPM_STEP;
            if (robot.shooter.getCurrentRPM() > 0) robot.shooter.setRPM(teleopRpm);
        } else if (gamepad1.dpadDownWasPressed()) {
            teleopRpm = Math.max(0, teleopRpm - DPAD_RPM_STEP);
            if (robot.shooter.getCurrentRPM() > 0) robot.shooter.setRPM(teleopRpm);
        }

        // G2 B: first press starts the lookup-table shooter, next press stops it
        if (gamepad2.bWasPressed()) {
            lutShooterOn = !lutShooterOn;
            if (!lutShooterOn) robot.shooter.stopShoot();
        }
        if (lutShooterOn) {
            // RPM from SHOOTER_LUT at the tracker's Pinpoint distance; fixed RPM until there's a pose
            double distance = turretTracker.getPinpointDistanceInches();
            int rpm = Double.isFinite(distance) ? robot.shooter.getRpmbyDistance(distance) : teleopRpm;
            if (rpm != robot.shooter.getCurrentRPM()) robot.shooter.setRPM(rpm);
        }

        // Press Gamepad 2 stick buttons once per 10 RPM adjustment.
        if (gamepad2.right_stick_button && !oldGamepad2RightStickButton) {
            robot.shooter.setRPM(robot.shooter.getCurrentRPM() + RPM_TRIM_STEP);
        } else if (gamepad2.left_stick_button && !oldGamepad2LeftStickButton) {
            robot.shooter.setRPM(Math.max(0, robot.shooter.getCurrentRPM() - RPM_TRIM_STEP));
        }
        oldGamepad2LeftStickButton = gamepad2.left_stick_button;
        oldGamepad2RightStickButton = gamepad2.right_stick_button;

        // ------------------ GATE CONTROLS ------------------
        // Right bumper: the gate opens once the flywheel first reaches speed, then the intake feeds
        // only while the flywheel is at speed, pausing through each ball's velocity dip.
        if (!gamepad2.right_bumper) {
            manualFeedReady = false;
        } else if (!manualFeedReady && robot.shooter.getCurrentRPM() > 0
                && robot.shooter.reachedSpeed()) {
            manualFeedReady = true;
        }
        if ((gamepad2.right_bumper && manualFeedReady) || gamepad2.left_bumper) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }

        // ------------------ INTAKE & FEEDER CONTROLS ------------------
        if (gamepad2.right_bumper) {
            if (manualFeedReady && robot.shooter.reachedSpeed()) {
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
        } else if (gamepad2.left_bumper) {
            // Rapid fire: same as right bumper but feeds right away with no flywheel speed check
            robot.intake.shootArtifacts();
            if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                robot.pollenTracker.removePollen();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        } else if (gamepad2.right_trigger > 0.1) {
            // Forward intake (Right Trigger)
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
        telemetry.addData("Tracking", turretTracker.getTrackedHiveStatus());
        telemetry.addData("Turret", autoAimAvailable ? turretTracker.getTrackingStatus()
                : turretTracker.getTrackingStatus() + " | NO FIELD START");
        int shooterTarget = robot.shooter.getCurrentRPM();
        telemetry.addData("Shooter", shooterTarget == 0 ? "OFF"
                : robot.shooter.reachedSpeed() ? "READY" : "SPINNING UP");
        telemetry.addData("Shooter RPM", "%.0f (target %d%s)", robot.shooter.getVelocity(),
                robot.shooter.getCurrentRPM(), lutShooterOn ? ", lookup table" : "");
        telemetry.addData("Goal Distance", "%.1f in", turretTracker.getPinpointDistanceInches());
        Pose pose = follower.pose();
        telemetry.addData("Pose", "(%.1f, %.1f) in @ %.1f°", pose.x(), pose.y(), Math.toDegrees(pose.heading()));
        double shooterVelocity = ENABLE_DEBUG_TELEMETRY || powerMonitor != null
                ? robot.shooter.getVelocity() : Double.NaN;
        if (powerMonitor != null) {
            powerMonitor.sample(shooterTarget, shooterVelocity);
            telemetry.addData("Power log", powerMonitor.status());
        }
        if (ENABLE_FLOWER_ARM_DEBUG_TELEMETRY || ENABLE_DEBUG_TELEMETRY) {
            flowerArm.addTelemetry(telemetry);
        }
        if (ENABLE_DEBUG_TELEMETRY) {
            telemetry.addData("Shooter Speed", "target=%d | actual=%.1f", shooterTarget, shooterVelocity);
            telemetry.addData("RPM Trim", "G2 L-stick -10 | R-stick +10");
            telemetry.addData("G2 D-pad", "Up=%b Down=%b", gamepad2.dpad_up, gamepad2.dpad_down);
            telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
            turretTracker.addZoneTelemetry(telemetry);
        }
        telemetry.update();
    }

    private void readAllianceSelection() {
        if (gamepad1.y) {
            Robot.updateAlliance("BLUE");
        } else if (gamepad1.x) {
            Robot.updateAlliance("RED");
        }
    }

    private void handleStandalonePoseButton() {
        if (gamepad1.aWasPressed()) {
            follower.setPose(STANDALONE_START_POSE);
            autoAimAvailable = true;
            awaitingInitialPinpointPose = true;
            turretTracker.resetForPoseChange();
        }
    }

    private void updateTurret() {
        // G2 X toggles tracking; turning it either way drops any manual turret angle
        boolean toggle = gamepad2.xWasPressed();
        if (toggle) {
            autoAim = !autoAim;
            if (!autoAim) turretTracker.cancelReturnToZero();
            turretTracker.clearTurretTarget();
        }
        boolean recover = gamepad2.yWasPressed();
        boolean center = gamepad2.startWasPressed();
        if (center) {
            turretTracker.clearTurretTarget();  // otherwise the turret would swing back after centering
            turretTracker.requestReturnToZero();
        }

        if (gamepad1.dpadLeftWasPressed()) turretTracker.adjustStaticOffsetDeg(-AIM_TRIM_STEP_DEG);
        if (gamepad1.dpadRightWasPressed()) turretTracker.adjustStaticOffsetDeg(AIM_TRIM_STEP_DEG);

        // Pedro already read Pinpoint in follower.update(). Use the same pose and velocity.
        boolean poseReady = pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY;
        Pose pose = poseReady && autoAimAvailable ? follower.pose() : null;
        if (awaitingInitialPinpointPose && PinpointHiveTracker.hasPose(pose)) {
            autoAimAvailable = PinpointHiveTracker.hasFieldPose(pose);
            awaitingInitialPinpointPose = false;
        }
        TurretTracker.AimMode mode = autoAimAvailable && autoAim
                ? TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT : TurretTracker.AimMode.OFF;
        // Tracking off: G2 D-pad Left/Right turns the turret 10° per press and holds that angle
        boolean stepLeft = gamepad2.dpadLeftWasPressed();
        boolean stepRight = gamepad2.dpadRightWasPressed();
        if (mode == TurretTracker.AimMode.OFF) {
            if (stepLeft) turretTracker.stepTurretTargetDeg(MANUAL_TURRET_STEP_DEG);
            if (stepRight) turretTracker.stepTurretTargetDeg(-MANUAL_TURRET_STEP_DEG);
        }
        turretTracker.update(pose, pose == null ? null : follower.velocity(),
                new TurretTracker.Inputs("BLUE".equals(Robot.currentAlliance), mode, false, 0.0));
        if (toggle || center || stepLeft || stepRight) {
            forwardResetStatus = null;
        } else if (!autoAim && recover) {
            forwardResetStatus = turretTracker.resetForwardForSession();
        }
        if (!autoAim) {
            telemetry.addData("G2 Y / Forward reset", forwardResetStatus == null
                    ? "Point straight ahead, then press Y" : forwardResetStatus);
        }
    }

    @Override
    public void stop() {
        try {
            if (turretTracker != null) turretTracker.stop();
            if (flowerArm != null) flowerArm.stop();
            robot.shooter.stopShoot();
            robot.intake.stopIntake();
            robot.pollenTracker.clear();
            robot.gate.close();
        } finally {
            Robot.lastKnownPose = null;
            Robot.lastKnownTurretAngleDeg = Double.NaN;
            if (powerMonitor != null) powerMonitor.stop();
        }
    }
}
