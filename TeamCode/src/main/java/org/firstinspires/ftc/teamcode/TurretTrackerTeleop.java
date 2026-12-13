package org.firstinspires.ftc.teamcode;

import com.pedropathing.drivetrain.DrivePowers;
import com.pedropathing.drivetrain.Drivetrain;
import com.pedropathing.localization.Localizer;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.Servo;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.Locale;

/**
 * Competition TeleOp powered by Limelight-only {@link TurretTracker} with integrated MelonBotics
 * absolute encoder and manual driver pipeline switching (Pinpoint bypassed so it cannot stall or
 * interfere with driving or tracking).
 *
 * <p>Limelight Hive Pipelines:
 * <ul>
 *   <li><b>RED Alliance</b>: Hive 1 = Pipeline 0, Hive 2 = Pipeline 4</li>
 *   <li><b>BLUE Alliance</b>: Hive 1 = Pipeline 2, Hive 2 = Pipeline 3</li>
 * </ul>
 * Automatic field-half pipeline switching is disabled so the robot only switches pipelines when
 * the driver presses a button.
 *
 * <p>Gamepad 1 (Driver + Limelight &amp; Turret Controls):
 * <ul>
 *   <li><b>Left Stick / Right Stick X / RT</b>: Mecanum drive (RT = 25% slow mode)</li>
 *   <li><b>Cross (✕)</b>: RED Hive 1 — Pipeline 0</li>
 *   <li><b>Square (□)</b>: RED Hive 2 — Pipeline 4</li>
 *   <li><b>Triangle (△)</b>: BLUE Hive 1 — Pipeline 2</li>
 *   <li><b>Circle (○)</b>: BLUE Hive 2 — Pipeline 3</li>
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
 *   <li><b>Y</b>: Toggle Limelight Auto Turret Tracking ON / OFF</li>
 *   <li><b>Start</b>: Reset turret direction to 0° straight forward via MelonBotics encoder</li>
 *   <li><b>Left Bumper</b>: Stop shooter (also disables auto-RPM)</li>
 *   <li><b>Right Bumper</b>: Open gate &amp; feed/shoot artifacts</li>
 *   <li><b>Right Trigger / Left Trigger</b>: Intake forward / reverse</li>
 *   <li><b>Back</b>: Clear cargo queue</li>
 * </ul>
 * </p>
 */
@TeleOp(name = "TurretTrackerTeleop", group = "Competition")
public class TurretTrackerTeleop extends OpMode {

    // ------------------ LIVE TUNING STEPS ------------------
    private static final double STATIC_OFFSET_STEP_DEG = 0.5;

    // ------------------ DRIVE / MISC ------------------
    private static final double DEAD_ZONE = 0.1;
    private static final double FLOWER_UP_POSITION = 0.1;
    private static final double FLOWER_DOWN_POSITION = 0.58;

    private Timer shootIntervalTimer;
    private Drivetrain drivetrain;
    private Localizer pinpointLocalizer;
    private boolean inheritedAutoPose = false;
    private Robot robot;
    private TurretTracker tracker;
    private Servo flowerServo;

    // Limelight tracking starts ON; flywheel auto-RPM starts OFF for safety.
    private boolean autoTrackEnabled = true;
    private boolean autoFlywheelEnabled = false;

    // Manual alliance & same-color hive pipeline selection (RED: 0/4, BLUE: 2/3)
    private boolean blueAllianceSelected = false;
    private boolean secondaryHiveSelected = false;

    // Rising-edge button latches
    private boolean prevGp1Cross = false;
    private boolean prevGp1Square = false;
    private boolean prevGp1Triangle = false;
    private boolean prevGp1Circle = false;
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

        // Optional pipeline preselection at init press
        if (gamepad1.triangle) {
            blueAllianceSelected = true;
            secondaryHiveSelected = false;
        } else if (gamepad1.circle) {
            blueAllianceSelected = true;
            secondaryHiveSelected = true;
        } else if (gamepad1.square) {
            blueAllianceSelected = false;
            secondaryHiveSelected = true;
        } else if (gamepad1.cross) {
            blueAllianceSelected = false;
            secondaryHiveSelected = false;
        } else {
            blueAllianceSelected = "BLUE".equalsIgnoreCase(Robot.currentAlliance);
            secondaryHiveSelected = false;
        }

        // Direct mecanum drivetrain so driving always works reliably
        drivetrain = Constants.createDrivetrain(hardwareMap);

        // Enable Pinpoint so the turret continuously aims at the selected goal's default field coordinates
        // (wrapped safely so a Pinpoint fault degrades cleanly to Limelight-only without crashing)
        inheritedAutoPose = (Robot.lastKnownPose != null);
        try {
            pinpointLocalizer = Constants.createLocalizer(hardwareMap);
            seedStartPoseForAlliance();
        } catch (Exception e) {
            pinpointLocalizer = null;
        }

        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        // Synthesize Pinpoint (always points at default goal coords) + Limelight (locks onto AprilTag):
        // Auto-switches between same-alliance hive pipelines across X = 72" (RED: 0<->4, BLUE: 2<->3),
        // while Cross/Square/Triangle/Circle still allow direct manual pipeline selection anytime.
        tracker.setAutoFieldHalfSwitchEnabled(pinpointLocalizer != null);
        tracker.setPinpointFallbackEnabled(pinpointLocalizer != null);
        tracker.setTurretLimitDeg(TurretTracker.DEFAULT_TURRET_LIMIT_DEG);
        // 0° comes from the saved turret zero (TurretZero); Back re-zeros and saves it
        applySelectedHiveTarget();
        tracker.start();

        try {
            flowerServo = hardwareMap.get(Servo.class, "flowerServo");
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } catch (Exception e) {
            flowerServo = null;
        }

        showPipelineTelemetry();
    }

    @Override
    public void init_loop() {
        // Allow driver to choose pipeline during INIT before pressing Play
        boolean changed = handlePipelineAndAllianceButtons(true);
        if (changed && !inheritedAutoPose) {
            seedStartPoseForAlliance();
        }

        if (gamepad1.back && !prevGp1Back) {
            tracker.zeroTurretEncoder();
        }
        prevGp1Back = gamepad1.back;

        // Keep Pinpoint + Limelight warm without driving turret motor during INIT
        Pose initPose = readPinpointPoseSafe();
        if (initPose != null) {
            tracker.update(false, false, 0.0, initPose);
        } else {
            tracker.update(false, false, 0.0);
        }

        showPipelineTelemetry();
    }

    @Override
    public void start() {
        shootIntervalTimer.reset();
        robot.cargoTracker.resetPowerMonitor();
        tracker.cancelReturnToZero();
        // Keep the original 0° starting position captured during init() (do not re-zero here)
        tracker.setAutoFieldHalfSwitchEnabled(pinpointLocalizer != null);
        tracker.setPinpointFallbackEnabled(pinpointLocalizer != null);
        applySelectedHiveTarget();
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
            Pose p = pinpointLocalizer.pose();
            if (p != null
                    && Double.isFinite(p.x())
                    && Double.isFinite(p.y())
                    && Double.isFinite(p.heading())) {
                return p;
            }
        } catch (Exception ignored) {
            pinpointLocalizer = null;
            if (tracker != null) {
                tracker.setPinpointFallbackEnabled(false);
            }
        }
        return null;
    }

    private void applySelectedHiveTarget() {
        TurretTracker.FieldHalf side;
        int pipeline;
        double goalX;
        double goalY;

        if (blueAllianceSelected) {
            Robot.updateAlliance("BLUE");
            side = TurretTracker.FieldHalf.BLUE_SIDE;
            if (!secondaryHiveSelected) {
                pipeline = Robot.PIPELINE_ID_BLUE;       // Pipe 2 (Blue Hive 1)
                goalX = TurretTracker.DEFAULT_BLUE_GOAL_X;
                goalY = TurretTracker.DEFAULT_BLUE_GOAL_Y;
            } else {
                pipeline = Robot.PIPELINE_ID_BLUE_2;     // Pipe 3 (Blue Hive 2)
                goalX = TurretTracker.DEFAULT_BLUE_GOAL_2_X;
                goalY = TurretTracker.DEFAULT_BLUE_GOAL_2_Y;
            }
        } else {
            Robot.updateAlliance("RED");
            side = TurretTracker.FieldHalf.RED_SIDE;
            if (!secondaryHiveSelected) {
                pipeline = Robot.PIPELINE_ID_RED;        // Pipe 0 (Red Hive 1)
                goalX = TurretTracker.DEFAULT_RED_GOAL_X;
                goalY = TurretTracker.DEFAULT_RED_GOAL_Y;
            } else {
                pipeline = Robot.PIPELINE_ID_RED_2;      // Pipe 4 (Red Hive 2)
                goalX = TurretTracker.DEFAULT_RED_GOAL_2_X;
                goalY = TurretTracker.DEFAULT_RED_GOAL_2_Y;
            }
        }
        tracker.setHiveTarget(side, pipeline, goalX, goalY);
    }

    private String getActiveHiveLabel() {
        int pipe = (tracker != null) ? tracker.getPipelineIndex() : (blueAllianceSelected ? Robot.PIPELINE_ID_BLUE : Robot.PIPELINE_ID_RED);
        if (pipe == Robot.PIPELINE_ID_RED) return "RED Hive 1 (Pipe 0, Y<72)";
        if (pipe == Robot.PIPELINE_ID_RED_2) return "RED Hive 2 (Pipe 4, Y>72)";
        if (pipe == Robot.PIPELINE_ID_BLUE) return "BLUE Hive 1 (Pipe 2, Y<72)";
        if (pipe == Robot.PIPELINE_ID_BLUE_2) return "BLUE Hive 2 (Pipe 3, Y>72)";
        return (blueAllianceSelected ? "BLUE" : "RED") + " (Pipe " + pipe + ")";
    }

    /**
     * Direct 1-button-per-pipeline selection on Gamepad 1 (PlayStation / Xbox face buttons):
     * <ul>
     *   <li><b>Cross (✕ / A)</b>: RED Hive 1 — Pipeline 0</li>
     *   <li><b>Square (□ / X)</b>: RED Hive 2 — Pipeline 4</li>
     *   <li><b>Triangle (△ / Y)</b>: BLUE Hive 1 — Pipeline 2</li>
     *   <li><b>Circle (○ / B)</b>: BLUE Hive 2 — Pipeline 3</li>
     * </ul>
     *
     * @return {@code true} if the pipeline changed on this loop.
     */
    private boolean handlePipelineAndAllianceButtons(boolean inInit) {
        boolean changed = false;

        if (gamepad1.cross && !prevGp1Cross) {
            blueAllianceSelected = false;
            secondaryHiveSelected = false;
            applySelectedHiveTarget();
            changed = true;
        }
        prevGp1Cross = gamepad1.cross;

        if (gamepad1.square && !prevGp1Square) {
            blueAllianceSelected = false;
            secondaryHiveSelected = true;
            applySelectedHiveTarget();
            changed = true;
        }
        prevGp1Square = gamepad1.square;

        if (gamepad1.triangle && !prevGp1Triangle) {
            blueAllianceSelected = true;
            secondaryHiveSelected = false;
            applySelectedHiveTarget();
            changed = true;
        }
        prevGp1Triangle = gamepad1.triangle;

        if (gamepad1.circle && !prevGp1Circle) {
            blueAllianceSelected = true;
            secondaryHiveSelected = true;
            applySelectedHiveTarget();
            changed = true;
        }
        prevGp1Circle = gamepad1.circle;

        if (changed && !inInit) {
            gamepad1.rumble(120);
        }
        return changed;
    }

    private void showPipelineTelemetry() {
        telemetry.addLine("=== CHANGE PIPELINE (GAMEPAD 1) ===");
        telemetry.addData("ACTIVE PIPELINE", getActiveHiveLabel());
        telemetry.addData("Desired AprilTag Detected", tracker != null && tracker.isTargetVisible());
        telemetry.addData("Turret / Mode", tracker != null
                ? String.format(Locale.US, "ang=%.1f°/±%.0f° | err=%.1f° | pwr=%.2f | PP=%s | %s",
                        tracker.getTurretAngleDeg(),
                        tracker.getTurretLimitDeg(),
                        tracker.getAimErrorDeg(),
                        tracker.getCommandedTurretPower(),
                        pinpointLocalizer != null ? "ON" : "OFF",
                        tracker.getTrackingStatus())
                : "INIT");
        telemetry.addLine("Cross    (X)  = RED  Hive 1 (Pipe 0)");
        telemetry.addLine("Square   ([]) = RED  Hive 2 (Pipe 4)");
        telemetry.addLine("Triangle (/\\) = BLUE Hive 1 (Pipe 2)");
        telemetry.addLine("Circle   (O)  = BLUE Hive 2 (Pipe 3)");
        /* --- Other telemetry commented out for now ---
        telemetry.addData("Active Hive", "%s | AutoTrack=%s | AutoRPM=%s",
                getActiveHiveLabel(),
                autoTrackEnabled ? "ON" : "OFF",
                autoFlywheelEnabled ? "ON" : "OFF");
        tracker.addTelemetry(telemetry);
        robot.cargoTracker.addTelemetry(telemetry);
        telemetry.addData("Shooter RPM", "target=%d | actual=%.1f",
                robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
        if (flowerServo != null) {
            telemetry.addData("Flower Arm", "%.2f", flowerServo.getPosition());
        }
        telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
        */
        telemetry.update();
    }

    @Override
    public void loop() {
        // ------------------ DIRECT PIPELINE BUTTONS (GAMEPAD 1: Cross/Square/Triangle/Circle) ------------------
        handlePipelineAndAllianceButtons(false);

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
                robot.turret.stop();
                tracker.resetControllerState();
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
            tracker.resetControllerState();
        }
        prevGp1L3 = gamepad1.left_stick_button;

        // ------------------ DRIVETRAIN (DIRECT MECANUM) ------------------
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? 0.25 : 1.0;

        drivetrain.drive(new DrivePowers(yInput * powerScale, xInput * powerScale, turnInput * powerScale), true);

        // ------------------ SYNTHESIZED PINPOINT (DEFAULT GOALS) + LIMELIGHT TRACKER ------------------
        double manualTurretPower = 0.0;
        if (gamepad2.dpad_left && !gamepad2.dpad_right) {
            manualTurretPower = Turret.DEFAULT_TURRET_POWER;
        } else if (gamepad2.dpad_right && !gamepad2.dpad_left) {
            manualTurretPower = -Turret.DEFAULT_TURRET_POWER;
        }

        // Feed driver chassis turn stick for 0ms counter-rotation and pass live Pinpoint pose
        tracker.setDriverTurnCommand(turnInput * powerScale);
        Pose currentPose = readPinpointPoseSafe();
        if (currentPose != null) {
            tracker.update(autoTrackEnabled, autoFlywheelEnabled, manualTurretPower, currentPose);
        } else {
            tracker.update(autoTrackEnabled, autoFlywheelEnabled, manualTurretPower);
        }

        // ------------------ VOLTAGE CARGO TRACKER & POWER DRAIN MONITOR ------------------
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.cargoTracker.update(drivetrainMagnitude);

        if (robot.cargoTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        if (gamepad2.back) {
            robot.cargoTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        if (flowerServo != null) {
            if (gamepad2.dpad_up) {
                flowerServo.setPosition(FLOWER_UP_POSITION);
            } else if (gamepad2.dpad_down) {
                flowerServo.setPosition(FLOWER_DOWN_POSITION);
            }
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
            if (shootIntervalTimer.milliseconds() > 450 && !robot.cargoTracker.isEmpty()) {
                robot.cargoTracker.popShooterCargo();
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

        // ------------------ TELEMETRY (PIPELINE & TAG DETECTION ONLY FOR NOW) ------------------
        robot.shooter.shooterLightUpdate();
        showPipelineTelemetry();
    }

    @Override
    public void stop() {
        Robot.lastKnownPose = null;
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
            try { robot.cargoTracker.clear(); } catch (Exception ignored) {}
            try { robot.gate.close(); } catch (Exception ignored) {}
        }
    }
}
