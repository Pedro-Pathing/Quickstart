package org.firstinspires.ftc.teamcode;

import android.util.Log;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

import java.util.ArrayList;
import java.util.List;
import java.util.Locale;

/**
 * Unified Telemetry-Guided Diagnostic &amp; Tuner Test OpMode.
 *
 * <p>Starts on a component selection menu that prompts the driver via telemetry to pick which
 * subsystem to check and live-tune. Hold <b>LB + RB</b> from any screen to safely stop all
 * motors and return to the menu.</p>
 *
 * <ul>
 *   <li><b>MENU</b>: D-Pad Up/Down to select a component, A to enter.</li>
 *   <li><b>[1] DRIVETRAIN</b>: Sticks to drive, RT slow mode, D-Pad Up/Down tunes slow scale, A resets pose.</li>
 *   <li><b>[2] SHOOTER (RPM + PIDF)</b>: A toggles flywheel, B cycles presets, X stops, Y switches RPM vs PIDF tuning,
 *       D-Pad Up/Down tunes RPM (±25) or selected P/I/D/F gain, RB feeds test shot.</li>
 *   <li><b>[3] INTAKE</b>: A forward, B feed, Y reverse, X stop; D-Pad Left/Right selects Intake vs Feed power,
 *       D-Pad Up/Down tunes power (±0.05) live.</li>
 *   <li><b>[4] TURRET (Encoder + Limelight)</b>: LT/RT manual jog, B Return-to-Zero via MelonBotics encoder,
 *       Back calibrate 0°, Y toggle Limelight Auto-Track, X toggle Red/Blue pipeline,
 *       D-Pad Left/Right selects Manual Power / Static Offset / Invert, D-Pad Up/Down tunes live.</li>
 *   <li><b>[5] GATE</b>: A toggles Open/Closed, D-Pad Left/Right selects Closed vs Open position,
 *       D-Pad Up/Down tunes servo position (±0.02) and moves the gate immediately.</li>
 *   <li><b>[6] FLOWER ARM</b>: A toggles Up/Down, D-Pad Left/Right selects Up vs Down position,
 *       D-Pad Up/Down tunes servo position (±0.02). In continuous mode, D-Pad Up raises and Down lowers.</li>
 *   <li><b>[7] LIMELIGHT LUT</b>: Live AprilTag distance + auto-track, A toggles flywheel,
 *       D-Pad Up/Down tunes RPM (±10), RB shoots, Start records (distance, RPM) pair.</li>
 *   <li><b>[8] FULL TELEOP</b>: Integrated competition TeleOp test.</li>
 * </ul>
 */
@TeleOp(name = "Diagnostic Test", group = "Test")
public class DiagnosticTest extends OpMode {

    private static final String TAG = "DiagnosticTuner";

    // ── Mode Enum ──────────────────────────────────────────────────
    public enum Mode {
        MENU("[0] COMPONENT MENU"),
        DRIVETRAIN("[1] DRIVETRAIN"),
        SHOOTER("[2] SHOOTER (RPM + PIDF)"),
        INTAKE("[3] INTAKE"),
        TURRET("[4] TURRET (ENC + LL)"),
        GATE("[5] GATE"),
        FLOWER_ARM("[6] FLOWER ARM"),
        LIMELIGHT_LUT("[7] LIMELIGHT LUT"),
        TELEOP("[8] FULL TELEOP");

        public final String label;
        Mode(String label) { this.label = label; }
    }

    private static final Mode[] SELECTABLE_MODES = {
        Mode.DRIVETRAIN,
        Mode.SHOOTER,
        Mode.INTAKE,
        Mode.TURRET,
        Mode.GATE,
        Mode.FLOWER_ARM,
        Mode.LIMELIGHT_LUT,
        Mode.TELEOP
    };

    private static final String[] PIDF_NAMES = {"P", "I", "D", "F"};
    private static final int[] SHOOTER_PRESETS = {1150, 1375, Shooter.TELEOP_RPM, 1525};
    private static final String[] SHOOTER_PRESET_NAMES = {"Close(1150)", "Mid(1375)", "TeleOp(" + Shooter.TELEOP_RPM + ")", "Far(1525)"};
    private static final String[] TURRET_PARAM_NAMES = {"Manual Power", "Static Offset (deg)", "Invert Direction"};

    private static final double DEAD_ZONE = 0.1;

    private Mode currentMode = Mode.MENU;
    private int menuCursor = 0;

    // ── Subsystems ─────────────────────────────────────────────────
    private Follower follower;
    private Robot robot;
    private TurretTracker tracker;
    private FlowerArm flowerArm;
    private DcMotorEx leftFrontMotor, rightFrontMotor, leftRearMotor, rightRearMotor;

    // ── Timers ─────────────────────────────────────────────────────
    private Timer modeSwitchTimer;
    private Timer rapidTimer;
    private Timer shootIntervalTimer;
    private boolean isRapidFireOn = false;

    // ── Rising-Edge Button Latches (GP1) ───────────────────────────
    private boolean prevA, prevB, prevX, prevY, prevStart, prevBack;
    private boolean prevUp, prevDown, prevLeft, prevRight, prevLb, prevRb;

    // ── Drivetrain Tuner State ─────────────────────────────────────
    private double slowModeScale = 0.25;

    // ── Shooter RPM + PIDF Tuner State ─────────────────────────────
    private int manualRPM = Shooter.TELEOP_RPM;
    private int shooterPresetIndex = 2;
    private boolean shooterActive = false;
    private boolean shooterPidfSubmode = false;
    private final double[] shooterPidf = {
        Shooter.VELOCITY_P, Shooter.VELOCITY_I, Shooter.VELOCITY_D, Shooter.VELOCITY_F
    };
    private int selectedPidfIndex = 0;
    private double pidfStepSize = 1.0;
    private boolean wasReversing = false;

    // ── Intake Tuner State ─────────────────────────────────────────
    private enum IntakeState { STOPPED, FORWARD, FEED, REVERSE }
    private IntakeState intakeRunState = IntakeState.STOPPED;
    private int selectedIntakeParam = 0; // 0 = Intake Power, 1 = Feed Power

    // ── Turret / Encoder / Limelight Tuner State ───────────────────
    private double turretTestPower = Turret.DEFAULT_TURRET_POWER;
    private boolean turretAutoTrack = false;
    private int selectedTurretParam = 0; // 0 = Manual Power, 1 = Static Offset, 2 = Invert

    // ── Gate Tuner State ───────────────────────────────────────────
    private double gateClosedPos = Gate.DEFAULT_POSITION;
    private double gateOpenPos = Gate.OPEN_POSITION;
    private boolean gateCommandedOpen = false;
    private int selectedGateParam = 0; // 0 = Closed/Default Pos, 1 = Open Pos

    // ── Flower Arm Tuner State ─────────────────────────────────────
    private double flowerUpPos = FlowerArm.UP_POSITION;
    private double flowerDownPos = FlowerArm.DOWN_POSITION;
    private boolean flowerCommandedDown = false;
    private int selectedFlowerParam = 0; // 0 = Up Pos, 1 = Down Pos

    // ── Limelight LUT Tuner State ──────────────────────────────────
    private int lutRpm = Shooter.TELEOP_RPM;
    private boolean lutFlywheelOn = false;
    private final List<String> lutRecords = new ArrayList<>();

    // ── Lifecycle ──────────────────────────────────────────────────
    @Override
    public void init() {
        telemetry.setMsTransmissionInterval(20);

        follower = Constants.create(hardwareMap);
        follower.setPose(new Pose(0, 0, 0));

        robot = new Robot(hardwareMap, telemetry);
        tracker = new TurretTracker(robot);
        tracker.setAlliance(Robot.currentAlliance);
        tracker.start();

        flowerArm = FlowerArm.tryCreate(hardwareMap);

        leftFrontMotor = hardwareMap.tryGet(DcMotorEx.class, "leftFront");
        rightFrontMotor = hardwareMap.tryGet(DcMotorEx.class, "rightFront");
        leftRearMotor = hardwareMap.tryGet(DcMotorEx.class, "leftRear");
        rightRearMotor = hardwareMap.tryGet(DcMotorEx.class, "rightRear");

        modeSwitchTimer = new Timer();
        rapidTimer = new Timer();
        shootIntervalTimer = new Timer();

        telemetry.addLine("=== UNIFIED DIAGNOSTIC & TUNER TEST ===");
        telemetry.addLine("Press START to open the Component Selection Menu.");
        telemetry.addLine("Inside any component: hold LB + RB to return to Menu.");
        telemetry.update();
    }

    @Override
    public void start() {
        modeSwitchTimer.reset();
        rapidTimer.reset();
        shootIntervalTimer.reset();
        switchMode(Mode.MENU);
    }

    @Override
    public void loop() {
        // Compute rising edges for GP1 once per loop
        boolean aEdge = gamepad1.a && !prevA;
        boolean bEdge = gamepad1.b && !prevB;
        boolean xEdge = gamepad1.x && !prevX;
        boolean yEdge = gamepad1.y && !prevY;
        boolean startEdge = gamepad1.start && !prevStart;
        boolean backEdge = gamepad1.back && !prevBack;
        boolean upEdge = gamepad1.dpad_up && !prevUp;
        boolean downEdge = gamepad1.dpad_down && !prevDown;
        boolean leftEdge = gamepad1.dpad_left && !prevLeft;
        boolean rightEdge = gamepad1.dpad_right && !prevRight;
        boolean lbEdge = gamepad1.left_bumper && !prevLb;
        boolean rbEdge = gamepad1.right_bumper && !prevRb;

        prevA = gamepad1.a;
        prevB = gamepad1.b;
        prevX = gamepad1.x;
        prevY = gamepad1.y;
        prevStart = gamepad1.start;
        prevBack = gamepad1.back;
        prevUp = gamepad1.dpad_up;
        prevDown = gamepad1.dpad_down;
        prevLeft = gamepad1.dpad_left;
        prevRight = gamepad1.dpad_right;
        prevLb = gamepad1.left_bumper;
        prevRb = gamepad1.right_bumper;

        // Universal safe return to Menu: hold LB + RB
        if (currentMode != Mode.MENU
                && gamepad1.left_bumper && gamepad1.right_bumper
                && modeSwitchTimer.milliseconds() > 400) {
            switchMode(Mode.MENU);
            return;
        }

        // Header Telemetry
        telemetry.addLine("=================================");
        telemetry.addData(">> MODE", currentMode.label);
        if (currentMode != Mode.MENU) {
            telemetry.addLine("Return to Menu: Hold LB + RB");
        }
        telemetry.addLine("---------------------------------");

        switch (currentMode) {
            case MENU:
                loopMenu(aEdge, upEdge, downEdge);
                break;
            case DRIVETRAIN:
                loopDrivetrain(aEdge, upEdge, downEdge);
                break;
            case SHOOTER:
                loopShooter(aEdge, bEdge, xEdge, yEdge, upEdge, downEdge, leftEdge, rightEdge, lbEdge, rbEdge);
                break;
            case INTAKE:
                loopIntake(aEdge, bEdge, xEdge, yEdge, upEdge, downEdge, leftEdge, rightEdge);
                break;
            case TURRET:
                loopTurret(bEdge, xEdge, yEdge, backEdge, upEdge, downEdge, leftEdge, rightEdge);
                break;
            case GATE:
                loopGate(aEdge, upEdge, downEdge, leftEdge, rightEdge);
                break;
            case FLOWER_ARM:
                loopFlowerArm(aEdge, upEdge, downEdge, leftEdge, rightEdge);
                break;
            case LIMELIGHT_LUT:
                loopLimelightLut(aEdge, xEdge, startEdge, upEdge, downEdge);
                break;
            case TELEOP:
                loopTeleop(xEdge, yEdge);
                break;
        }

        telemetry.addLine("=================================");
        telemetry.update();
    }

    // ── Mode Switching Helper ──────────────────────────────────────
    public void switchMode(Mode newMode) {
        stopAllSubsystems();
        isRapidFireOn = false;
        wasReversing = false;
        shooterActive = false;
        intakeRunState = IntakeState.STOPPED;
        turretAutoTrack = false;
        lutFlywheelOn = false;
        if (tracker != null) {
            tracker.cancelReturnToZero();
            tracker.resetControllerState();
        }
        currentMode = newMode;
        if (modeSwitchTimer != null) {
            modeSwitchTimer.reset();
        }
        if (gamepad1 != null) gamepad1.rumble(150);
    }

    public void stopAllSubsystems() {
        if (flowerArm != null) flowerArm.stop();
        if (robot != null) {
            if (robot.shooter != null) robot.shooter.stopFlyWheel();
            if (robot.intake != null) robot.intake.intakeStop();
            if (robot.turret != null) robot.turret.stop();
            if (robot.gate != null) robot.gate.close();
        }
        if (follower != null) {
            follower.manual(0, 0, 0);
            follower.update();
        }
    }

    // ════════════════════════════════════════════════════════════════
    //  [0] COMPONENT SELECTION MENU
    // ════════════════════════════════════════════════════════════════
    private void loopMenu(boolean aEdge, boolean upEdge, boolean downEdge) {
        if (upEdge) {
            menuCursor = wrapIndex(menuCursor, -1, SELECTABLE_MODES.length);
        } else if (downEdge) {
            menuCursor = wrapIndex(menuCursor, 1, SELECTABLE_MODES.length);
        } else if (aEdge && modeSwitchTimer.milliseconds() > 300) {
            switchMode(SELECTABLE_MODES[menuCursor]);
            return;
        }

        telemetry.addLine("[PROMPT] Choose a component to check & tune:");
        telemetry.addLine("  D-Pad Up/Down: Move cursor | A: Open Tuner");
        telemetry.addLine("---------------------------------");
        for (int i = 0; i < SELECTABLE_MODES.length; i++) {
            String prefix = (i == menuCursor) ? ">> " : "   ";
            telemetry.addLine(prefix + SELECTABLE_MODES[i].label);
        }
    }

    // ════════════════════════════════════════════════════════════════
    //  [1] DRIVETRAIN DIAGNOSTIC & SLOW-SCALE TUNER
    // ════════════════════════════════════════════════════════════════
    private void loopDrivetrain(boolean aEdge, boolean upEdge, boolean downEdge) {
        if (upEdge) {
            slowModeScale = stepValue(slowModeScale, 0.05, 0.10, 1.00);
        } else if (downEdge) {
            slowModeScale = stepValue(slowModeScale, -0.05, 0.10, 1.00);
        }

        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double scale = gamepad1.right_trigger > 0.5 ? slowModeScale : 1.0;

        follower.manual(yInput * scale, xInput * scale, turnInput * scale);
        follower.update();

        if (aEdge) {
            follower.setPose(new Pose(0, 0, 0));
        }

        Pose p = follower.pose();
        telemetry.addLine("[PROMPT] Drive with sticks; hold RT for slow mode.");
        telemetry.addLine("  D-Pad Up/Down: Tune Slow Scale (±0.05) | A: Reset Pose");
        telemetry.addData("Slow Mode Scale", "%.2f (%s)", slowModeScale, scale < 1.0 ? "ACTIVE" : "FULL");
        telemetry.addData("Pose (X, Y)", "(%.2f, %.2f) in | Heading %.1f°", p.x(), p.y(), Math.toDegrees(p.heading()));
        telemetry.addData("Wheel Amps", "LF=%.1f RF=%.1f LR=%.1f RR=%.1f A",
                readMotorAmps(leftFrontMotor), readMotorAmps(rightFrontMotor),
                readMotorAmps(leftRearMotor), readMotorAmps(rightRearMotor));
    }

    // ════════════════════════════════════════════════════════════════
    //  [2] SHOOTER (RPM + FLYWHEEL PIDF TUNER)
    // ════════════════════════════════════════════════════════════════
    private void loopShooter(boolean aEdge, boolean bEdge, boolean xEdge, boolean yEdge,
                             boolean upEdge, boolean downEdge, boolean leftEdge, boolean rightEdge,
                             boolean lbEdge, boolean rbEdge) {
        if (yEdge) {
            shooterPidfSubmode = !shooterPidfSubmode;
        }
        if (aEdge) {
            shooterActive = !shooterActive;
            if (shooterActive) {
                robot.shooter.setRPM(manualRPM);
            } else {
                robot.shooter.stopFlyWheel();
            }
        }
        if (bEdge) {
            shooterPresetIndex = wrapIndex(shooterPresetIndex, 1, SHOOTER_PRESETS.length);
            manualRPM = SHOOTER_PRESETS[shooterPresetIndex];
            if (shooterActive) {
                robot.shooter.setRPM(manualRPM);
            }
        }
        if (xEdge) {
            shooterActive = false;
            robot.shooter.stopFlyWheel();
        }

        if (!shooterPidfSubmode) {
            // RPM Tuning Sub-mode
            if (upEdge) {
                manualRPM = (int) stepValue(manualRPM, 25, 0, 2600);
                if (shooterActive) robot.shooter.setRPM(manualRPM);
            } else if (downEdge) {
                manualRPM = (int) stepValue(manualRPM, -25, 0, 2600);
                if (shooterActive) robot.shooter.setRPM(manualRPM);
            } else if (rightEdge) {
                manualRPM = (int) stepValue(manualRPM, 5, 0, 2600);
                if (shooterActive) robot.shooter.setRPM(manualRPM);
            } else if (leftEdge) {
                manualRPM = (int) stepValue(manualRPM, -5, 0, 2600);
                if (shooterActive) robot.shooter.setRPM(manualRPM);
            }
        } else {
            // PIDF Tuning Sub-mode
            if (leftEdge) {
                selectedPidfIndex = wrapIndex(selectedPidfIndex, -1, 4);
            } else if (rightEdge) {
                selectedPidfIndex = wrapIndex(selectedPidfIndex, 1, 4);
            } else if (upEdge) {
                shooterPidf[selectedPidfIndex] = Math.max(0.0, shooterPidf[selectedPidfIndex] + pidfStepSize);
                robot.shooter.setPIDFCoefficients(shooterPidf[0], shooterPidf[1], shooterPidf[2], shooterPidf[3]);
            } else if (downEdge) {
                shooterPidf[selectedPidfIndex] = Math.max(0.0, shooterPidf[selectedPidfIndex] - pidfStepSize);
                robot.shooter.setPIDFCoefficients(shooterPidf[0], shooterPidf[1], shooterPidf[2], shooterPidf[3]);
            }
            if (lbEdge && !gamepad1.right_bumper) {
                pidfStepSize = Math.max(0.001, pidfStepSize / 10.0);
            } else if (rbEdge && !gamepad1.left_bumper) {
                pidfStepSize = Math.min(100.0, pidfStepSize * 10.0);
            }
        }

        // Momentary reverse (RT) or feed test shot (RB when in RPM mode)
        if (gamepad1.right_trigger > 0.5) {
            robot.shooter.startReverseShoot();
            wasReversing = true;
        } else if (wasReversing) {
            if (shooterActive) robot.shooter.setRPM(manualRPM);
            else robot.shooter.stopFlyWheel();
            wasReversing = false;
        }

        if (!shooterPidfSubmode && gamepad1.right_bumper && !gamepad1.left_bumper) {
            robot.gate.open();
            robot.intake.feedBalls();
        } else {
            robot.gate.close();
            robot.intake.stopIntake();
        }

        double actualVel = robot.shooter.getVelocity();
        telemetry.addLine(shooterPidfSubmode
                ? "[PROMPT] SHOOTER PIDF TUNER (Y = switch to RPM mode)"
                : "[PROMPT] SHOOTER RPM TUNER (Y = switch to PIDF mode)");
        telemetry.addLine("  A: Toggle Flywheel | B: Cycle Preset | X: STOP | RT: Reverse");
        if (!shooterPidfSubmode) {
            telemetry.addLine("  D-Pad Up/Down: ±25 RPM | Left/Right: ±5 RPM | RB: Feed Test Shot");
        } else {
            telemetry.addLine("  D-Pad L/R: Select P/I/D/F | Up/Down: Adjust | LB/RB: Step ×0.1/×10");
        }
        telemetry.addData("Flywheel", "%s | Preset=%s", shooterActive ? "RUNNING" : "OFF", SHOOTER_PRESET_NAMES[shooterPresetIndex]);
        telemetry.addData("RPM", "Target=%d | Actual=%.1f | Err=%+.1f | Ready=%s",
                manualRPM, actualVel, manualRPM - actualVel, robot.shooter.reachedSpeed() ? "YES" : "NO");
        telemetry.addData("PIDF", String.format(Locale.US, "%sP=%.3f %sI=%.3f %sD=%.3f %sF=%.3f (step=%.3f)",
                selectedPidfIndex == 0 && shooterPidfSubmode ? ">" : "", shooterPidf[0],
                selectedPidfIndex == 1 && shooterPidfSubmode ? ">" : "", shooterPidf[1],
                selectedPidfIndex == 2 && shooterPidfSubmode ? ">" : "", shooterPidf[2],
                selectedPidfIndex == 3 && shooterPidfSubmode ? ">" : "", shooterPidf[3],
                pidfStepSize));
        telemetry.addData("Motor Amps", "%.2f A", readMotorAmps(robot.shooter.shooterMotor));
    }

    // ════════════════════════════════════════════════════════════════
    //  [3] INTAKE DIAGNOSTIC & POWER TUNER
    // ════════════════════════════════════════════════════════════════
    private void loopIntake(boolean aEdge, boolean bEdge, boolean xEdge, boolean yEdge,
                            boolean upEdge, boolean downEdge, boolean leftEdge, boolean rightEdge) {
        if (leftEdge || rightEdge) {
            selectedIntakeParam = (selectedIntakeParam == 0) ? 1 : 0;
        }
        if (upEdge) {
            if (selectedIntakeParam == 0) {
                robot.intake.setIntakePower(stepValue(robot.intake.getIntakePower(), 0.05, 0.05, 1.0));
            } else {
                robot.intake.setShootingPower(stepValue(robot.intake.getShootingPower(), 0.05, 0.05, 1.0));
            }
        } else if (downEdge) {
            if (selectedIntakeParam == 0) {
                robot.intake.setIntakePower(stepValue(robot.intake.getIntakePower(), -0.05, 0.05, 1.0));
            } else {
                robot.intake.setShootingPower(stepValue(robot.intake.getShootingPower(), -0.05, 0.05, 1.0));
            }
        }

        if (aEdge) intakeRunState = IntakeState.FORWARD;
        else if (bEdge) intakeRunState = IntakeState.FEED;
        else if (yEdge) intakeRunState = IntakeState.REVERSE;
        else if (xEdge) intakeRunState = IntakeState.STOPPED;

        switch (intakeRunState) {
            case FORWARD: robot.intake.startIntake(); break;
            case FEED:    robot.intake.shootArtifacts(); break;
            case REVERSE: robot.intake.startReverseIntake(); break;
            case STOPPED: robot.intake.intakeStop(); break;
        }

        telemetry.addLine("[PROMPT] Activate intake, then tune power with D-Pad Up/Down:");
        telemetry.addLine("  A: Forward | B: Feed | Y: Reverse | X: STOP");
        telemetry.addLine("  D-Pad L/R: Select Intake vs Feed Power | Up/Down: ±0.05");
        telemetry.addData("State", "%s (Applied Power=%.2f)", intakeRunState, robot.intake.getPower());
        telemetry.addData("Tuned Powers", "%sIntake=%.2f | %sFeed=%.2f",
                selectedIntakeParam == 0 ? ">" : "", robot.intake.getIntakePower(),
                selectedIntakeParam == 1 ? ">" : "", robot.intake.getShootingPower());
        telemetry.addData("Motor Amps", "%.2f A", readMotorAmps(robot.intake.intakeMotor));
    }

    // ════════════════════════════════════════════════════════════════
    //  [4] TURRET (MANUAL + MELONBOTICS ENCODER + LIMELIGHT TUNER)
    // ════════════════════════════════════════════════════════════════
    private void loopTurret(boolean bEdge, boolean xEdge, boolean yEdge, boolean backEdge,
                            boolean upEdge, boolean downEdge, boolean leftEdge, boolean rightEdge) {
        if (leftEdge) {
            selectedTurretParam = wrapIndex(selectedTurretParam, -1, TURRET_PARAM_NAMES.length);
        } else if (rightEdge) {
            selectedTurretParam = wrapIndex(selectedTurretParam, 1, TURRET_PARAM_NAMES.length);
        }

        if (upEdge || downEdge) {
            double dir = upEdge ? 1.0 : -1.0;
            if (selectedTurretParam == 0) {
                turretTestPower = stepValue(turretTestPower, dir * 0.05, 0.10, 1.00);
            } else if (selectedTurretParam == 1) {
                tracker.adjustStaticOffsetDeg(dir * 0.5);
            } else if (selectedTurretParam == 2) {
                tracker.toggleInvertTurretDirection();
                tracker.resetControllerState();
            }
        }

        if (yEdge) {
            turretAutoTrack = !turretAutoTrack;
            if (!turretAutoTrack) {
                tracker.cancelReturnToZero();
                robot.turret.stop();
            }
        }
        if (xEdge) {
            TurretTracker.FieldHalf next = (tracker.getActiveFieldHalf() == TurretTracker.FieldHalf.RED_SIDE)
                    ? TurretTracker.FieldHalf.BLUE_SIDE
                    : TurretTracker.FieldHalf.RED_SIDE;
            tracker.setFieldHalf(next);
            tracker.resetControllerState();
        }
        if (backEdge) {
            tracker.zeroTurretEncoder();
        }
        if (bEdge) {
            tracker.requestReturnToZero();
        }

        // Manual jog with LT (CCW) / RT (CW)
        double manualPower = 0.0;
        if (gamepad1.left_trigger > 0.15) {
            manualPower = -turretTestPower * gamepad1.left_trigger;
        } else if (gamepad1.right_trigger > 0.15) {
            manualPower = turretTestPower * gamepad1.right_trigger;
        }

        tracker.update(turretAutoTrack, false, manualPower);

        telemetry.addLine("[PROMPT] Jog with LT/RT, B=Zero Turret, Back=Calibrate 0°:");
        telemetry.addLine("  Y: Toggle LL AutoTrack | X: Flip Red/Blue Pipe");
        telemetry.addLine("  D-Pad L/R: Select Param | Up/Down: Tune Value");
        telemetry.addData("Selected Param", "> %s", TURRET_PARAM_NAMES[selectedTurretParam]);
        telemetry.addData("Tuned Values", "ManualPwr=%.2f | StaticOff=%.1f° | Invert=%s",
                turretTestPower, tracker.getStaticOffsetDeg(), tracker.isInvertTurretDirection() ? "YES" : "NO");
        tracker.addTelemetry(telemetry);
        telemetry.addData("Turret Amps", "%.2f A", robot.turret.getCurrentAmps());
    }

    // ════════════════════════════════════════════════════════════════
    //  [5] GATE DIAGNOSTIC & POSITION TUNER
    // ════════════════════════════════════════════════════════════════
    private void loopGate(boolean aEdge, boolean upEdge, boolean downEdge,
                          boolean leftEdge, boolean rightEdge) {
        if (leftEdge || rightEdge) {
            selectedGateParam = (selectedGateParam == 0) ? 1 : 0;
        }
        if (upEdge) {
            if (selectedGateParam == 0) {
                gateClosedPos = clampServoPos(gateClosedPos + 0.02);
            } else {
                gateOpenPos = clampServoPos(gateOpenPos + 0.02);
            }
        } else if (downEdge) {
            if (selectedGateParam == 0) {
                gateClosedPos = clampServoPos(gateClosedPos - 0.02);
            } else {
                gateOpenPos = clampServoPos(gateOpenPos - 0.02);
            }
        }

        if (aEdge) {
            gateCommandedOpen = !gateCommandedOpen;
        }
        // Keep Gate static test positions synced & move servo live so user sees physical position immediately
        Gate.TEST_DEFAULT_POSITION = gateClosedPos;
        Gate.TEST_OPEN_POSTITION = gateOpenPos;
        double targetPos = gateCommandedOpen ? gateOpenPos : gateClosedPos;
        robot.gate.setPosition(targetPos);

        telemetry.addLine("[PROMPT] Press A to toggle OPEN/CLOSED, tune with D-Pad:");
        telemetry.addLine("  D-Pad L/R: Select Closed vs Open Pos | Up/Down: ±0.02");
        telemetry.addData("Gate State", "%s (Servo=%.2f)", gateCommandedOpen ? "OPEN" : "CLOSED", robot.gate.getPosition());
        telemetry.addData("Tuned Positions", "%sClosed=%.2f | %sOpen=%.2f",
                selectedGateParam == 0 ? ">" : "", gateClosedPos,
                selectedGateParam == 1 ? ">" : "", gateOpenPos);
        telemetry.addData("Copy to Gate.java", "DEFAULT=%.2f | OPEN=%.2f", gateClosedPos, gateOpenPos);
    }

    // ════════════════════════════════════════════════════════════════
    //  [6] FLOWER ARM DIAGNOSTIC & POSITION TUNER
    // ════════════════════════════════════════════════════════════════
    private void loopFlowerArm(boolean aEdge, boolean upEdge, boolean downEdge,
                               boolean leftEdge, boolean rightEdge) {
        if (flowerArm == null) {
            telemetry.addData("Flower Arm", "NOT CONNECTED");
            return;
        }
        if (flowerArm.isContinuous()) {
            if (gamepad1.dpad_up) {
                flowerArm.raise();
            } else if (gamepad1.dpad_down) {
                flowerArm.lower();
            }
            flowerArm.update();
            telemetry.addLine("D-Pad Up: Raise/home | Down: Lower from home");
            flowerArm.addTelemetry(telemetry);
            return;
        }

        if (leftEdge || rightEdge) {
            selectedFlowerParam = (selectedFlowerParam == 0) ? 1 : 0;
        }
        if (upEdge) {
            if (selectedFlowerParam == 0) {
                flowerUpPos = clampServoPos(flowerUpPos + 0.02);
            } else {
                flowerDownPos = clampServoPos(flowerDownPos + 0.02);
            }
        } else if (downEdge) {
            if (selectedFlowerParam == 0) {
                flowerUpPos = clampServoPos(flowerUpPos - 0.02);
            } else {
                flowerDownPos = clampServoPos(flowerDownPos - 0.02);
            }
        }

        if (aEdge) {
            flowerCommandedDown = !flowerCommandedDown;
        }

        double targetPos = flowerCommandedDown ? flowerDownPos : flowerUpPos;
        flowerArm.setTuningPosition(targetPos);

        telemetry.addLine("[PROMPT] Press A to toggle UP/DOWN, tune with D-Pad:");
        telemetry.addLine("  D-Pad L/R: Select Up vs Down Pos | Up/Down: ±0.02");
        flowerArm.addTelemetry(telemetry);
        telemetry.addData("Tuned Positions", "%sUp=%.2f | %sDown=%.2f",
                selectedFlowerParam == 0 ? ">" : "", flowerUpPos,
                selectedFlowerParam == 1 ? ">" : "", flowerDownPos);
    }

    // ════════════════════════════════════════════════════════════════
    //  [7] LIMELIGHT DISTANCE -> RPM LOOKUP TABLE TUNER
    // ════════════════════════════════════════════════════════════════
    private void loopLimelightLut(boolean aEdge, boolean xEdge, boolean startEdge,
                                  boolean upEdge, boolean downEdge) {
        if (aEdge) {
            lutFlywheelOn = !lutFlywheelOn;
            if (lutFlywheelOn) robot.shooter.setRPM(lutRpm);
            else robot.shooter.stopFlyWheel();
        }
        if (xEdge) {
            TurretTracker.FieldHalf next = (tracker.getActiveFieldHalf() == TurretTracker.FieldHalf.RED_SIDE)
                    ? TurretTracker.FieldHalf.BLUE_SIDE
                    : TurretTracker.FieldHalf.RED_SIDE;
            tracker.setFieldHalf(next);
            tracker.resetControllerState();
        }
        if (upEdge) {
            lutRpm = (int) stepValue(lutRpm, 10, 0, 2600);
            if (lutFlywheelOn) robot.shooter.setRPM(lutRpm);
        } else if (downEdge) {
            lutRpm = (int) stepValue(lutRpm, -10, 0, 2600);
            if (lutFlywheelOn) robot.shooter.setRPM(lutRpm);
        }

        // Drive gently while tuning LUT if desired
        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        follower.manual(yInput * 0.6, xInput * 0.6, turnInput * 0.6);
        follower.update();

        tracker.update(true, false, 0.0);

        if (gamepad1.right_bumper && !gamepad1.left_bumper) {
            robot.gate.open();
            robot.intake.feedBalls();
        } else if (gamepad1.right_trigger > 0.2) {
            robot.gate.close();
            robot.intake.startIntake();
        } else {
            robot.gate.close();
            robot.intake.stopIntake();
        }

        if (startEdge && tracker.isTargetVisible()) {
            String entry = String.format(Locale.US, "SHOOTER_LUT.put(%.1f, %.1f);",
                    tracker.getDistanceInches(), (double) lutRpm);
            lutRecords.add(entry);
            Log.i(TAG, entry);
        }

        telemetry.addLine("[PROMPT] Aim at AprilTag, dial RPM, press START to record LUT point:");
        telemetry.addLine("  A: Toggle Flywheel | D-Pad U/D: ±10 RPM | RB: Shoot | RT: Intake | X: Flip Pipe");
        telemetry.addData("LUT Tuning", "Dist=%.1f in | Target=%d RPM | Actual=%.1f | Tag=%d",
                tracker.getDistanceInches(), lutRpm, robot.shooter.getVelocity(), tracker.getLockedTagId());
        telemetry.addData("Recorded Points", lutRecords.size());
        if (!lutRecords.isEmpty()) {
            telemetry.addData("Last Entry", lutRecords.get(lutRecords.size() - 1));
        }
    }

    // ════════════════════════════════════════════════════════════════
    //  [8] FULL TELEOP INTEGRATION TEST
    // ════════════════════════════════════════════════════════════════
    private void loopTeleop(boolean xEdge, boolean yEdge) {
        if (yEdge) {
            Robot.updateAlliance("BLUE");
            tracker.setAlliance("BLUE");
        } else if (xEdge) {
            Robot.updateAlliance("RED");
            tracker.setAlliance("RED");
        }

        double xInput = Math.abs(gamepad1.left_stick_x) > DEAD_ZONE ? -gamepad1.left_stick_x : 0;
        double yInput = Math.abs(gamepad1.left_stick_y) > DEAD_ZONE ? -gamepad1.left_stick_y : 0;
        double turnInput = Math.abs(gamepad1.right_stick_x) > DEAD_ZONE ? -gamepad1.right_stick_x : 0;
        double powerScale = gamepad1.right_trigger > 0.5 ? slowModeScale : 1.0;

        follower.manual(yInput * powerScale, xInput * powerScale, turnInput * powerScale);
        follower.update();

        Pose currentPose = follower.pose();
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.cargoTracker.update(drivetrainMagnitude);

        double manualTurret = 0.0;
        if (gamepad2.dpad_left && !gamepad2.dpad_right) manualTurret = Turret.DEFAULT_TURRET_POWER;
        else if (gamepad2.dpad_right && !gamepad2.dpad_left) manualTurret = -Turret.DEFAULT_TURRET_POWER;
        tracker.update(true, false, manualTurret, currentPose);

        if (gamepad2.x) robot.shooter.startFarShoot();
        else if (gamepad2.b) robot.shooter.startCloseShoot();
        else if (gamepad2.left_bumper) robot.shooter.stopShoot();

        if (gamepad2.right_bumper) {
            robot.gate.open();
            robot.intake.shootArtifacts();
        } else if (gamepad2.right_trigger > 0.1) {
            robot.gate.close();
            robot.intake.startIntakeOnly();
        } else if (gamepad2.left_trigger > 0.1) {
            robot.gate.close();
            robot.intake.startReverseIntake();
        } else {
            robot.gate.close();
            robot.intake.stopIntake();
        }

        telemetry.addLine("[TELEOP INTEGRATION TEST]");
        telemetry.addData("Alliance / Side", "%s (%s)", Robot.currentAlliance, tracker.getActiveFieldHalf());
        telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        telemetry.addData("Flywheel", "Target=%d | Actual=%.1f", robot.shooter.getCurrentRPM(), robot.shooter.getVelocity());
        tracker.addTelemetry(telemetry);
        robot.cargoTracker.addTelemetry(telemetry);
    }

    // ── Pure Calculation Helpers (Unit-Testable) ──────────────────

    public static double clampServoPos(double pos) {
        double rounded = Math.round(pos * 100.0) / 100.0;
        return Math.max(0.0, Math.min(1.0, rounded));
    }

    public static double stepValue(double current, double delta, double min, double max) {
        double next = Math.round((current + delta) * 1000.0) / 1000.0;
        return Math.max(min, Math.min(max, next));
    }

    public static int wrapIndex(int current, int delta, int size) {
        if (size <= 0) return 0;
        return ((current + delta) % size + size) % size;
    }

    private double readMotorAmps(DcMotorEx motor) {
        if (motor == null) return 0.0;
        try {
            return motor.getCurrent(CurrentUnit.AMPS);
        } catch (Exception ignored) {
            return 0.0;
        }
    }

    // ── Getters for Inspection / Testing ───────────────────────────
    public Mode getCurrentMode() { return currentMode; }
    public boolean isRapidFireOn() { return isRapidFireOn; }
    public int getManualRPM() { return manualRPM; }
    public double getTurretTestPower() { return turretTestPower; }

    @Override
    public void stop() {
        if (tracker != null) tracker.stop();
        stopAllSubsystems();
    }
}
