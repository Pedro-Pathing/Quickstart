package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.pedropathing.utils.Timer;
import com.qualcomm.hardware.gobilda.GoBildaPinpointDriver;
import com.qualcomm.robotcore.eventloop.opmode.Disabled;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import org.firstinspires.ftc.teamcode.pedro.Constants;


/**
 * Competition TeleOp with zone-gated Pinpoint pre-aim and Limelight fine aim.
 *
 * <p>Gamepad 1 (Driver + Limelight &amp; Turret Controls):
 * <ul>
 *   <li><b>Left Stick / Right Stick X / RT</b>: Mecanum drive (RT = 25% slow mode)</li>
 *   <li><b>Cross / Square</b>: Red alliance</li>
 *   <li><b>Triangle / Circle</b>: Blue alliance</li>
 *   <li><b>D-Pad Down</b>: Reset turret direction to 0° straight forward via MelonBotics encoder</li>
 *   <li><b>Left Bumper</b>: Toggle Auto Turret Tracking ON / OFF (starts ON)</li>
 *   <li><b>Right Bumper</b>: Toggle Distance-Adjusted Flywheel RPM ON / OFF (starts OFF)</li>
 *   <li><b>D-Pad Left / Right</b>: Live-tune {@code staticOffsetDeg} (-0.5° / +0.5°)</li>
 *   <li><b>Left Stick Button (L3)</b>: Toggle turret tracking direction invert</li>
 *   <li><b>Back / Share</b>: Calibrate current turret position as 0° on the MelonBotics encoder</li>
 * </ul>
 *
 * <p>Gamepad 2 (Operator):
 * <ul>
 *   <li><b>D-Pad Left / Right</b>: Manual turret override (overrides auto-tracking &amp; return-to-zero)</li>
 *   <li><b>D-Pad Up / Down</b>: Flower arm UP / DOWN</li>
 *   <li><b>A / B</b>: Fixed shooter presets (1450 / 1475 RPM; disables auto-RPM)</li>
 *   <li><b>X</b>: Toggle Distance-Adjusted Flywheel RPM ON / OFF</li>
 *   <li><b>Y</b>: Toggle Auto Turret Tracking ON / OFF</li>
 *   <li><b>Start</b>: Reset turret direction to 0° straight forward via MelonBotics encoder</li>
 *   <li><b>Left Bumper</b>: Stop shooter (also disables auto-RPM)</li>
 *   <li><b>Right Bumper</b>: Open gate &amp; feed/shoot artifacts</li>
 *   <li><b>Right Trigger / Left Trigger</b>: Intake forward / reverse</li>
 *   <li><b>Back</b>: Clear the estimated pollen count</li>
 * </ul>
 * </p>
 */
@Disabled
@TeleOp(name = "TurretTrackerTeleop", group = "Competition")
public class TurretTrackerTeleop extends OpMode {

    // Enable detailed Driver Station telemetry for this OpMode when debugging.
    private static final boolean ENABLE_DEBUG_TELEMETRY = false;

    // ------------------ LIVE TUNING STEPS ------------------
    private static final double STATIC_OFFSET_STEP_DEG = 0.5;

    // ------------------ DRIVE / MISC ------------------
    private static final double DEAD_ZONE = 0.1;

    private Timer shootIntervalTimer;
    private Drivetrain drivetrain;
    private Localizer pinpointLocalizer;
    private GoBildaPinpointDriver pinpoint;
    private boolean inheritedAutoPose = false;
    private Robot robot;
    private TurretTracker tracker;
    private FlowerArm flowerArm;

    // Auto aim starts on. Distance-adjusted RPM starts off.
    private boolean autoTrackEnabled = true;
    private boolean autoFlywheelEnabled = false;

    private boolean blueAllianceSelected;

    // Rising-edge button latches
    private boolean prevGp1DpadDown = false;
    private boolean prevGp1Back = false;
    private boolean prevGp1Lb = false;
    private boolean prevGp1Rb = false;
    private boolean prevGp1DpadLeft = false;
    private boolean prevGp1DpadRight = false;
    private boolean prevGp1L3 = false;
    private boolean prevGp2X = false;
    private boolean prevGp2Y = false;
    private boolean prevGp2Start = false;

    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(20);
        shootIntervalTimer = new Timer();

        blueAllianceSelected = "BLUE".equalsIgnoreCase(Robot.currentAlliance);
        readAllianceSelection();

        // Direct mecanum drivetrain so driving always works reliably
        drivetrain = Constants.createDrivetrain(hardwareMap);

        inheritedAutoPose = (Robot.lastKnownPose != null);
        try {
            pinpointLocalizer = Constants.createLocalizer(hardwareMap);
            pinpoint = hardwareMap.get(GoBildaPinpointDriver.class, Constants.pinpointConfig.name.get());
            seedStartPoseForAlliance();
        } catch (Exception e) {
            pinpointLocalizer = null;
        }

        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot, inheritedAutoPose ? Robot.lastKnownTurretAngleDeg : Double.NaN);
        flowerArm = FlowerArm.tryCreate(hardwareMap);

        showTelemetry(true);
    }

    @Override
    public void init_loop() {
        if (readAllianceSelection() && !inheritedAutoPose) {
            seedStartPoseForAlliance();
        }

        if (gamepad1.back && !prevGp1Back) {
            tracker.zeroTurretEncoder();
        }
        prevGp1Back = gamepad1.back;

        tracker.update(readPinpointPoseSafe(), null,
                new TurretTracker.Inputs(blueAllianceSelected, TurretTracker.AimMode.OFF, false, 0.0));

        showTelemetry(true);
    }

    @Override
    public void start() {
        shootIntervalTimer.reset();
        tracker.cancelReturnToZero();
    }

    private void seedStartPoseForAlliance() {
        if (pinpointLocalizer == null) {
            return;
        }
        try {
            if (Robot.lastKnownPose != null) {
                pinpointLocalizer.setPose(Robot.lastKnownPose);
            } else if (blueAllianceSelected) {
                pinpointLocalizer.setPose(new Pose(88.0, 135.0, Math.toRadians(270.0)));
            } else {
                pinpointLocalizer.setPose(new Pose(56.0, 8.0, Math.toRadians(90.0)));
            }
        } catch (Exception ignored) {
            pinpointLocalizer = null;
        }
    }

    private Pose readPinpointPoseSafe() {
        if (pinpointLocalizer == null) {
            return null;
        }
        try {
            pinpointLocalizer.update();
            if (pinpoint.getDeviceStatus() == GoBildaPinpointDriver.DeviceStatus.READY) {
                return pinpointLocalizer.pose();
            }
        } catch (RuntimeException ignored) {
            // A missed localization update suspends aim for this loop.
        }
        return null;
    }

    private boolean readAllianceSelection() {
        boolean previous = blueAllianceSelected;
        if (gamepad1.cross || gamepad1.square) {
            blueAllianceSelected = false;
        } else if (gamepad1.triangle || gamepad1.circle) {
            blueAllianceSelected = true;
        }
        String selectedAlliance = blueAllianceSelected ? "BLUE" : "RED";
        if (!selectedAlliance.equals(Robot.currentAlliance)) {
            Robot.updateAlliance(selectedAlliance);
        }
        return previous != blueAllianceSelected;
    }

    private void showTelemetry(boolean initializing) {
        telemetry.addData("Alliance / Hive",  Robot.currentAlliance);
        telemetry.addData("Turret", tracker.getTrackingStatus());
        robot.pollenTracker.addTelemetry(telemetry);
        telemetry.addData("Shooter", robot.shooter.getCurrentRPM() == 0 ? "OFF"
                : robot.shooter.reachedSpeed() ? "READY" : "SPINNING UP");

        if (initializing) {
            telemetry.addLine("G1 A/X selects Red | Y/B selects Blue");
        }
        if (ENABLE_DEBUG_TELEMETRY) {
            tracker.addZoneTelemetry(telemetry);
            telemetry.addData("Assist", "auto track=%s | auto flywheel=%s | Pinpoint=%s",
                    autoTrackEnabled, autoFlywheelEnabled, pinpointLocalizer != null);
            if (flowerArm != null) flowerArm.addTelemetry(telemetry);
            telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
        }
        telemetry.update();
    }

    @Override
    public void loop() {
        if (readAllianceSelection()) {
            gamepad1.rumble(120);
        }

        // ------------------ MELONBOTICS ENCODER ZERO / RETURN-TO-ZERO ------------------
        if (gamepad1.back && !prevGp1Back) {
            tracker.zeroTurretEncoder();
        }
        prevGp1Back = gamepad1.back;

        boolean requestZero = (gamepad1.dpad_down && !prevGp1DpadDown) || (gamepad2.start && !prevGp2Start);
        prevGp1DpadDown = gamepad1.dpad_down;
        prevGp2Start = gamepad2.start;
        if (requestZero) {
            tracker.requestReturnToZero();
        }

        // ------------------ LIMELIGHT TRACKING & TUNING TOGGLES ------------------
        boolean toggleTrack = (gamepad1.left_bumper && !prevGp1Lb) || (gamepad2.y && !prevGp2Y);
        prevGp1Lb = gamepad1.left_bumper;
        prevGp2Y = gamepad2.y;
        if (toggleTrack) {
            autoTrackEnabled = !autoTrackEnabled;
            if (!autoTrackEnabled) {
                tracker.cancelReturnToZero();
            }
        }

        boolean toggleFlywheel = (gamepad1.right_bumper && !prevGp1Rb) || (gamepad2.x && !prevGp2X);
        prevGp1Rb = gamepad1.right_bumper;
        prevGp2X = gamepad2.x;
        if (toggleFlywheel) {
            autoFlywheelEnabled = !autoFlywheelEnabled;
            if (!autoFlywheelEnabled) {
                robot.shooter.stopShoot();
            }
        }

        if (gamepad1.dpad_left && !prevGp1DpadLeft) {
            tracker.adjustStaticOffsetDeg(-STATIC_OFFSET_STEP_DEG);
        }
        prevGp1DpadLeft = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !prevGp1DpadRight) {
            tracker.adjustStaticOffsetDeg(STATIC_OFFSET_STEP_DEG);
        }
        prevGp1DpadRight = gamepad1.dpad_right;

        if (gamepad1.left_stick_button && !prevGp1L3) {
            tracker.toggleInvertTurretDirection();
        }
        prevGp1L3 = gamepad1.left_stick_button;

        // ------------------ DRIVETRAIN (DIRECT MECANUM) ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        drivetrain.drive(new DrivePowers(yInput * powerScale, xInput * powerScale, turnInput * powerScale), true);

        // ------------------ TURRET ------------------
        double manualTurretPower = 0.0;
        if (gamepad2.dpad_left && !gamepad2.dpad_right) {
            manualTurretPower = Turret.DEFAULT_TURRET_POWER;
        } else if (gamepad2.dpad_right && !gamepad2.dpad_left) {
            manualTurretPower = -Turret.DEFAULT_TURRET_POWER;
        }

        Pose pose = readPinpointPoseSafe();
        Velocity velocity = pose == null ? null : pinpointLocalizer.velocity();
        TurretTracker.AimMode mode = autoTrackEnabled
                ? TurretTracker.AimMode.PINPOINT_AND_LIMELIGHT : TurretTracker.AimMode.OFF;
        tracker.update(pose, velocity,
                new TurretTracker.Inputs(blueAllianceSelected, mode, autoFlywheelEnabled, manualTurretPower));

        // ------------------ POLLEN TRACKER ------------------
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.pollenTracker.update(drivetrainMagnitude);

        if (robot.pollenTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        if (gamepad2.back) {
            robot.pollenTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        if (flowerArm != null) {
            if (gamepad2.dpad_up) {
                flowerArm.home();
            } else if (gamepad2.dpad_down) {
                flowerArm.lower();
            }
            flowerArm.update();
        }

        // ------------------ SHOOTER MANUAL PRESETS (OVERRIDE AUTO-RPM) ------------------
        if (gamepad2.a) {
            autoFlywheelEnabled = false;
            robot.shooter.setRPM(1450);
        } else if (gamepad2.b) {
            autoFlywheelEnabled = false;
            robot.shooter.setRPM(1475);
        } else if (gamepad2.left_bumper) {
            autoFlywheelEnabled = false;
            robot.shooter.stopShoot();
        }

        // ------------------ GATE CONTROLS ------------------
        if (gamepad2.right_bumper) {
            robot.gate.open();
        } else {
            robot.gate.close();
        }

        // ------------------ INTAKE & FEEDER CONTROLS ------------------
        if (gamepad2.right_bumper) {
            robot.intake.shootArtifacts();
            if (shootIntervalTimer.milliseconds() > 450 && !robot.pollenTracker.isEmpty()) {
                robot.pollenTracker.removePollen();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);
        } else if (gamepad2.right_trigger > 0.1) {
            robot.intake.startIntakeOnly();
        } else if (gamepad2.left_trigger > 0.1) {
            robot.intake.startReverseIntake();
        } else {
            robot.intake.stopIntake();
        }

        // ------------------ TELEMETRY ------------------
        robot.shooter.shooterLightUpdate();
        showTelemetry(false);
    }

    @Override
    public void stop() {
        try {
            if (flowerArm != null) flowerArm.stop();
        } catch (Exception ignored) {}
        Robot.lastKnownPose = null;
        Robot.lastKnownTurretAngleDeg = Double.NaN;
        try {
            if (drivetrain != null) {
                drivetrain.stop();
            }
        } catch (Exception ignored) {}
        try {
            if (tracker != null) {
                tracker.stop();
            }
        } catch (Exception ignored) {}
        if (robot != null) {
            try { robot.shooter.stopShoot(); } catch (Exception ignored) {}
            try { robot.intake.stopIntake(); } catch (Exception ignored) {}
            try { robot.turret.stop(); } catch (Exception ignored) {}
            try { robot.pollenTracker.clear(); } catch (Exception ignored) {}
            try { robot.gate.close(); } catch (Exception ignored) {}
        }
    }
}
