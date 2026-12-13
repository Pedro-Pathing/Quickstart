package org.firstinspires.ftc.teamcode;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.utils.Timer;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.teamcode.pedro.Constants;

/**
 * Standard Robot TeleOp for FTC using Pedro Pathing 3.
 * Handles robot driving, shooter motor control, intake, rapid fire sequences,
 * and voltage-based cargo tracking.
 */
@TeleOp(name = "RobotTeleop", group = "Competition")
public class RobotTeleop extends OpMode {

    private Timer timer;
    private Timer rapidTimer;
    private Timer shootIntervalTimer;

    private Follower follower;
    private Robot robot;

    private static final double DEAD_ZONE = 0.1;
    private static final double FLOWER_UP_POSITION = 0.1;
    private static final double FLOWER_DOWN_POSITION = 0.58;
    private static final int RPM_TRIM_STEP = 10;
    private boolean isRapidFireOn = false;
    private boolean oldGamepad2LeftStickButton;
    private boolean oldGamepad2RightStickButton;
    private Servo flowerServo;
    private DcMotorEx leftFrontMotor;
    private DcMotorEx rightFrontMotor;
    private DcMotorEx leftRearMotor;
    private DcMotorEx rightRearMotor;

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
        flowerServo = hardwareMap.get(Servo.class, "flowerServo");
        flowerServo.setPosition(FLOWER_UP_POSITION);
        leftFrontMotor = hardwareMap.tryGet(DcMotorEx.class, "leftFront");
        rightFrontMotor = hardwareMap.tryGet(DcMotorEx.class, "rightFront");
        leftRearMotor = hardwareMap.tryGet(DcMotorEx.class, "leftRear");
        rightRearMotor = hardwareMap.tryGet(DcMotorEx.class, "rightRear");

        telemetry.addLine("RobotTeleop Initialized - Pedro Pathing 3");
        telemetry.addData("Alliance", Robot.currentAlliance);
        telemetry.update();
    }

    @Override
    public void start() {
        timer.reset();
        robot.cargoTracker.resetPowerMonitor();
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

        Pose currentPose = follower.pose();
        double distanceToGoal = robot.getDistanceFromGoal(follower);

        // ------------------ VOLTAGE CARGO TRACKER & POWER DRAIN MONITOR ------------------
        double drivetrainMagnitude = (Math.abs(xInput) + Math.abs(yInput) + Math.abs(turnInput)) * powerScale;
        robot.cargoTracker.update(drivetrainMagnitude);

        // Alert drivers when reaching maximum capacity (4/4 balls)
        if (robot.cargoTracker.checkAndClearFullCapacityAlert()) {
            gamepad1.rumble(300);
            gamepad2.rumble(300);
        }

        // Manual cargo queue reset override (Back on Gamepad 2)
        if (gamepad2.back) {
            robot.cargoTracker.clear();
        }

        // ------------------ FLOWER ARM ------------------
        if (gamepad2.dpad_up) {
            flowerServo.setPosition(FLOWER_UP_POSITION);
        } else if (gamepad2.dpad_down) {
            flowerServo.setPosition(FLOWER_DOWN_POSITION);
        }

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
            if (shootIntervalTimer.milliseconds() > 450 && !robot.cargoTracker.isEmpty()) {
                robot.cargoTracker.popShooterCargo();
                shootIntervalTimer.reset();
            }
            gamepad1.rumble(500);
            gamepad2.rumble(500);

            if (rapidTimer.milliseconds() >= 5750) {
                robot.shooter.stopFlyWheel();
                robot.intake.intakeStop();
                robot.cargoTracker.clear();
                isRapidFireOn = false;
            }
        } else if (gamepad2.right_bumper) {
            // Manual Shooting Feed (Right Bumper): wait for flywheel speed before feeding.
            if (robot.shooter.reachedSpeed()) {
                robot.intake.shootArtifacts();
                if (shootIntervalTimer.milliseconds() > 450 && !robot.cargoTracker.isEmpty()) {
                    robot.cargoTracker.popShooterCargo();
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
        robot.cargoTracker.addTelemetry(telemetry);
        telemetry.addData("Alliance", Robot.currentAlliance);
        telemetry.addData("Shooter Target RPM", robot.shooter.getCurrentRPM());
        telemetry.addData("Shooter Current RPM", "%.1f", robot.shooter.shooterMotor.getVelocity());
        telemetry.addData("Shooter Ready", robot.shooter.reachedSpeed());
        telemetry.addData("RPM Trim", "G2 L-stick: -10 | R-stick: +10");
        addMotorElectricalTelemetry();
        telemetry.addData("Flower Arm", "%.2f", flowerServo.getPosition());
        telemetry.addData("Gate", "%s (%.2f)", robot.gate.isOpen() ? "OPEN" : "CLOSED", robot.gate.getPosition());
        telemetry.addData("Rapid Fire Active", isRapidFireOn);
        telemetry.addData("Turret Power", "%.2f", robot.turret.getPower());
        telemetry.addData("Turret Position", robot.turret.getCurrentPosition());
        telemetry.addData("Goal Distance", "%.1f in", distanceToGoal);
        telemetry.addData("Pose", "(%.1f, %.1f) @ %.1f°", currentPose.x(), currentPose.y(), Math.toDegrees(currentPose.heading()));
        telemetry.update();
    }

    private void addMotorElectricalTelemetry() {
        double hubVoltage = getHubVoltage();
        double totalCurrent = 0.0;

        telemetry.addData("Hub Supply", "%.2f V", hubVoltage);
        totalCurrent += addMotorCurrent("Drive LF", leftFrontMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Drive RF", rightFrontMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Drive LR", leftRearMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Drive RR", rightRearMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Intake", robot.intake.intakeMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Turret", robot.turret.turretMotor, hubVoltage);
        totalCurrent += addMotorCurrent("Shooter", robot.shooter.shooterMotor, hubVoltage);
        telemetry.addData("Motor Current Total", "%.2f A", totalCurrent);
    }

    private double addMotorCurrent(String label, DcMotorEx motor, double hubVoltage) {
        if (motor == null) {
            telemetry.addData(label, "motor not found");
            return 0.0;
        }
        try {
            double current = motor.getCurrent(CurrentUnit.AMPS);
            double power = motor.getPower();
            double estimatedVoltage = Math.abs(power) * hubVoltage;
            telemetry.addData(label, "%.2f A | power %.2f | est. %.2f V",
                    current, power, estimatedVoltage);
            return current;
        } catch (RuntimeException error) {
            telemetry.addData(label, "current unavailable");
            return 0.0;
        }
    }

    private double getHubVoltage() {
        double minimumVoltage = Double.POSITIVE_INFINITY;
        for (VoltageSensor sensor : hardwareMap.voltageSensor) {
            double voltage = sensor.getVoltage();
            if (voltage > 0) {
                minimumVoltage = Math.min(minimumVoltage, voltage);
            }
        }
        return Double.isFinite(minimumVoltage) ? minimumVoltage : 0.0;
    }

    @Override
    public void stop() {
        robot.shooter.stopShoot();
        robot.intake.stopIntake();
        robot.turret.stop();
        robot.cargoTracker.clear();
        robot.gate.close();
    }
}
