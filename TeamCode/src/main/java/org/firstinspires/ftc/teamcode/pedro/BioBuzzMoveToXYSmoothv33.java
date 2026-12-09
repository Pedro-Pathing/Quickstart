package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "BioBuzz MoveToXY Smooth v33", group = "StarterBot")
public class BioBuzzMoveToXYSmoothv33 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;
    private CRServo leftIntake;
    private CRServo rightIntake;

    private final Pose START_POSE = new Pose(160.27, 124.25, Math.toRadians(165.77));

    private final double[] LEFT_BUMPER = {12.10, 93.51};
    private final double[] X_BUTTON    = {22.80, 134.23};
    private final double[] A_BUTTON    = {0.49, 27.72};
    private final double[] B_BUTTON    = {150.24, 5.44};
    private final double[] DPAD_RIGHT  = {-7.03, 58.0};
    private final double[] RIGHT_BUMPER = {175.30, 50.79};
    private final double[] Y_BUTTON    = {177.46, 96.77};

    private final double LEFT_BUMPER_HEADING = 166.60;
    private final double X_BUTTON_HEADING    = 130.82;
    private final double A_BUTTON_HEADING    = 215.68;
    private final double B_BUTTON_HEADING    = 299.86;
    private final double DPAD_RIGHT_HEADING  = 173.54;
    private final double RIGHT_BUMPER_HEADING = 344.77;
    private final double Y_BUTTON_HEADING    = 21.22;

    // v29-style sweet-spot arrival (gentler so it stops dancing)
    public final double ARRIVE_DISTANCE = 0.6;
    public final double DPAD_RIGHT_ARRIVE = 0.6;
    public final double HEADING_TOLERANCE = 0.8;
    public final double DPAD_RIGHT_HEADING_TOL = 0.8;

    public final double TURN_KP = 0.018;
    public final double MAX_TURN_POWER = 0.25;
    public final double MIN_TURN_POWER = 0.06;
    public final double FINAL_DRIVE_POWER = 0.12;
    public final double DPAD_RIGHT_FINAL_POWER = 0.08;

    // Joystick: start speed (v29) → max speed (v31)
    public final double START_DRIVE_SPEED = 0.45;
    public final double MAX_DRIVE_SPEED = 1.0;
    public final double START_STRAFE_SPEED = 0.30;
    public final double MAX_STRAFE_SPEED = 0.55;

    public final double SHOOTER_RPM = 2440;
    public final double LEFT_BUMPER_RPM = 2440;
    public final double RIGHT_BUMPER_RPM = 2440;
    public final double REVERSE_SHOOTER_RPM = 300;
    public final double TICKS_PER_REV = 28;
    public final double REVERSE_SHOOTER_TPS = REVERSE_SHOOTER_RPM * TICKS_PER_REV / 60.0;

    public final double LAUNCHER_KP = 27.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 14.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 6000;

    private double[] activeTarget = LEFT_BUMPER;
    private double activeHeadingDeg = LEFT_BUMPER_HEADING;
    private double activeShooterRpm = LEFT_BUMPER_RPM;

    private boolean goToPose = false;
    private boolean turning = false;
    private boolean finalDrive = false;
    private boolean autoShoot = false;
    private boolean headingReached = false;
    private boolean manualShoot = false;
    private boolean usingPath = false;
    private long shootStartMs = 0;

    private boolean leftBumperWas = false;
    private boolean xWas = false;
    private boolean aWas = false;
    private boolean bWas = false;
    private boolean dpadRightWas = false;
    private boolean rightBumperWas = false;
    private boolean yWas = false;

    private String lastButton = "none";
    private boolean isDpadRight = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setDirection(DcMotorSimple.Direction.FORWARD);
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        leftIntake = hardwareMap.get(CRServo.class, "leftintake");
        rightIntake = hardwareMap.get(CRServo.class, "rightintake");
    }

    @Override
    public void start() {
        follower.setPose(START_POSE);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose current = follower.pose();
        double currentHeadingDeg = Math.toDegrees(current.heading());

        boolean leftBumper = gamepad1.left_bumper;
        boolean xBtn = gamepad1.x;
        boolean aBtn = gamepad1.a;
        boolean bBtn = gamepad1.b;
        boolean dpadRight = gamepad1.dpad_right;
        boolean rightBumper = gamepad1.right_bumper;
        boolean yBtn = gamepad1.y;

        // Swapped: Left bumper now goes to old RIGHT_BUMPER spot
        if (leftBumper && !leftBumperWas) {
            activeTarget = RIGHT_BUMPER;
            activeHeadingDeg = RIGHT_BUMPER_HEADING;
            activeShooterRpm = RIGHT_BUMPER_RPM;
            lastButton = "LEFT BUMPER (old right)";
            isDpadRight = false;
            startPathFromCurrent(RIGHT_BUMPER, RIGHT_BUMPER_HEADING);
        }
        if (xBtn && !xWas) {
            activeTarget = X_BUTTON;
            activeHeadingDeg = X_BUTTON_HEADING;
            activeShooterRpm = SHOOTER_RPM;
            lastButton = "X";
            isDpadRight = false;
            startPathFromCurrent(X_BUTTON, X_BUTTON_HEADING);
        }
        if (aBtn && !aWas) {
            activeTarget = A_BUTTON;
            activeHeadingDeg = A_BUTTON_HEADING;
            activeShooterRpm = SHOOTER_RPM;
            lastButton = "A";
            isDpadRight = false;
            startPathFromCurrent(A_BUTTON, A_BUTTON_HEADING);
        }
        if (bBtn && !bWas) {
            activeTarget = B_BUTTON;
            activeHeadingDeg = B_BUTTON_HEADING;
            activeShooterRpm = SHOOTER_RPM;
            lastButton = "B";
            isDpadRight = false;
            startPathFromCurrent(B_BUTTON, B_BUTTON_HEADING);
        }
        if (dpadRight && !dpadRightWas) {
            activeTarget = DPAD_RIGHT;
            activeHeadingDeg = DPAD_RIGHT_HEADING;
            activeShooterRpm = SHOOTER_RPM;
            lastButton = "DPAD RIGHT";
            isDpadRight = true;
            startPathFromCurrent(DPAD_RIGHT, DPAD_RIGHT_HEADING);
        }
        // Swapped: Right bumper now goes to old LEFT_BUMPER spot
        if (rightBumper && !rightBumperWas) {
            activeTarget = LEFT_BUMPER;
            activeHeadingDeg = LEFT_BUMPER_HEADING;
            activeShooterRpm = LEFT_BUMPER_RPM;
            lastButton = "RIGHT BUMPER (old left)";
            isDpadRight = false;
            startPathFromCurrent(LEFT_BUMPER, LEFT_BUMPER_HEADING);
        }
        if (yBtn && !yWas) {
            activeTarget = Y_BUTTON;
            activeHeadingDeg = Y_BUTTON_HEADING;
            activeShooterRpm = SHOOTER_RPM;
            lastButton = "Y";
            isDpadRight = false;
            startPathFromCurrent(Y_BUTTON, Y_BUTTON_HEADING);
        }
        leftBumperWas = leftBumper;
        xWas = xBtn;
        aWas = aBtn;
        bWas = bBtn;
        dpadRightWas = dpadRight;
        rightBumperWas = rightBumper;
        yWas = yBtn;

        if (Math.abs(gamepad1.left_stick_y) > 0.15 || Math.abs(gamepad1.left_stick_x) > 0.15 ||
                Math.abs(gamepad1.right_stick_x) > 0.15) {
            goToPose = false;
            turning = false;
            finalDrive = false;
            autoShoot = false;
            manualShoot = false;
            usingPath = false;
            isDpadRight = false;
            follower.manual(0, 0, 0);
            drive(0, 0, 0);
        }

        double dx = activeTarget[0] - current.x();
        double dy = activeTarget[1] - current.y();
        double distance = Math.hypot(dx, dy);
        double headingErrorDeg = wrapDeg(activeHeadingDeg - currentHeadingDeg);

        double arriveLimit = isDpadRight ? DPAD_RIGHT_ARRIVE : ARRIVE_DISTANCE;
        double headingTol  = isDpadRight ? DPAD_RIGHT_HEADING_TOL : HEADING_TOLERANCE;
        double finalPower  = isDpadRight ? DPAD_RIGHT_FINAL_POWER : FINAL_DRIVE_POWER;

        if (usingPath) {
            if (!follower.isBusy()) {
                usingPath = false;
                finalDrive = true;
                drive(0, 0, 0);
            }
        }
        else if (finalDrive) {
            if (distance <= arriveLimit) {
                finalDrive = false;
                turning = true;
                drive(0, 0, 0);
            } else {
                double headingRad = Math.toRadians(currentHeadingDeg);
                double forward = (dx * Math.cos(headingRad) + dy * Math.sin(headingRad));
                double strafe  = (-dx * Math.sin(headingRad) + dy * Math.cos(headingRad));
                double mag = Math.hypot(forward, strafe);
                if (mag > 0.01) {
                    forward = (forward / mag) * finalPower;
                    strafe  = (strafe / mag) * 0.35;
                }
                drive(forward, strafe, 0);
            }
        }
        else if (turning) {
            if (Math.abs(headingErrorDeg) < headingTol) {
                turning = false;
                headingReached = true;
                autoShoot = true;
                shootStartMs = System.currentTimeMillis();
                drive(0, 0, 0);
            } else {
                double turnPower = Math.abs(headingErrorDeg) * TURN_KP;
                turnPower = Math.max(MIN_TURN_POWER, Math.min(MAX_TURN_POWER, turnPower));
                double turn = (headingErrorDeg > 0) ? turnPower : -turnPower;
                drive(0, 0, turn);
            }
        }
        else if (!autoShoot && !manualShoot) {
            double rawForward = deadband(gamepad1.left_stick_y);
            double rawStrafe  = deadband(gamepad1.left_stick_x);
            double turn       = -deadband(gamepad1.right_stick_x);

            double forwardPower = mapStick(Math.abs(rawForward), START_DRIVE_SPEED, MAX_DRIVE_SPEED);
            double strafePower  = mapStick(Math.abs(rawStrafe),  START_STRAFE_SPEED, MAX_STRAFE_SPEED);

            double forward = (rawForward == 0) ? 0 : -Math.signum(rawForward) * forwardPower;
            double strafe  = (rawStrafe == 0)  ? 0 : -Math.signum(rawStrafe)  * strafePower;

            drive(forward, strafe, turn);
        }

        long now = System.currentTimeMillis();
        double liveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;
        boolean reverseMode = gamepad1.dpad_left;

        double activeTps = activeShooterRpm * TICKS_PER_REV / 60.0;

        boolean movingToSpot = usingPath || finalDrive || turning;

        if (movingToSpot && !autoShoot) {
            intake.setPower(0);
            if (leftIntake != null) leftIntake.setPower(0);
            if (rightIntake != null) rightIntake.setPower(0);
            launcher.setVelocity(-activeTps);
            if (windmillCR != null) windmillCR.setPower(0.15);
        }
        else if (autoShoot && !(gamepad1.right_trigger > 0.3) && !reverseMode) {
            long elapsed = now - shootStartMs;

            if (elapsed < SHOOT_DURATION_MS) {
                launcher.setVelocity(activeTps);
                if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                    windmillCR.setPower(-0.35);
                }
                intake.setPower(0.25);
                if (leftIntake != null) leftIntake.setPower(0);
                if (rightIntake != null) rightIntake.setPower(0);
            } else {
                autoShoot = false;
                headingReached = false;
                launcher.setVelocity(0);
                if (windmillCR != null) windmillCR.setPower(0);
                intake.setPower(0);
                if (leftIntake != null) leftIntake.setPower(0);
                if (rightIntake != null) rightIntake.setPower(0);
            }
        } else if (!(gamepad1.right_trigger > 0.3) && !reverseMode) {
            launcher.setVelocity(0);
        }

        if (reverseMode) {
            launcher.setVelocity(-activeTps);
            if (windmillCR != null) windmillCR.setPower(0.15);
        }
        else if (gamepad1.left_trigger > 0.3) {
            intake.setPower(1.0);
            if (leftIntake != null) leftIntake.setPower(1.0);
            if (rightIntake != null) rightIntake.setPower(-1.0);
            launcher.setVelocity(-REVERSE_SHOOTER_TPS);
            if (windmillCR != null) windmillCR.setPower(-0.35);
        } else if (gamepad1.right_trigger > 0.3) {
            if (!manualShoot) {
                manualShoot = true;
                shootStartMs = now;
            }
            long elapsed = now - shootStartMs;
            launcher.setVelocity(activeTps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.35);
            }
        } else if (gamepad1.dpad_up) {
            intake.setPower(1.0);
            if (leftIntake != null) leftIntake.setPower(1.0);
            if (rightIntake != null) rightIntake.setPower(-1.0);
            launcher.setVelocity(-REVERSE_SHOOTER_TPS);
            if (windmillCR != null) windmillCR.setPower(-0.30);
        } else if (gamepad1.dpad_down) {
            intake.setPower(-1.0);
            if (leftIntake != null) leftIntake.setPower(-1.0);
            if (rightIntake != null) rightIntake.setPower(1.0);
            if (windmillCR != null) windmillCR.setPower(0.15);
        } else {
            if (!movingToSpot && !autoShoot && !manualShoot) {
                intake.setPower(0);
                if (leftIntake != null) leftIntake.setPower(0);
                if (rightIntake != null) rightIntake.setPower(0);
            }
            if (windmillCR != null && !autoShoot && !manualShoot && !movingToSpot && !reverseMode) {
                windmillCR.setPower(0);
            }
            if (!autoShoot && !manualShoot && !movingToSpot && !reverseMode) {
                launcher.setVelocity(0);
            }
            manualShoot = false;
        }

        telemetry.addData("last button", lastButton);
        telemetry.addData("x", "%.2f", current.x());
        telemetry.addData("y", "%.2f", current.y());
        telemetry.addData("heading", "%.2f", currentHeadingDeg);
        telemetry.addData("target heading", "%.2f", activeHeadingDeg);
        telemetry.addData("heading error", "%.2f", headingErrorDeg);
        telemetry.addData("dist to target", "%.2f", distance);
        telemetry.addData("using path", usingPath ? "YES" : "no");
        telemetry.addData("phase", usingPath ? "PATH" : (finalDrive ? "FINAL DRIVE" : (turning ? "TURNING" : (autoShoot ? "AUTO SHOOT" : (manualShoot ? "MANUAL SHOOT" : "idle")))));
        telemetry.addData("moving to spot", movingToSpot ? "YES (reverse only)" : "no");
        telemetry.addData("Shooter Target RPM", "%.0f", activeShooterRpm);
        telemetry.addData("Shooter Live RPM", "%.0f", liveRpm);
        telemetry.addData("Shooter Velocity (tps)", "%.0f", launcher.getVelocity());
        telemetry.addData("Shooter Power", "%.2f", launcher.getPower());
        telemetry.addData("windmill", (windmillCR != null && windmillCR.getPower() != 0) ? "ON" : "off");
        telemetry.addData("windmill power", windmillCR != null ? windmillCR.getPower() : 0);
        telemetry.addData("intake", intake.getPower() > 0 ? "FORWARD" : (intake.getPower() < 0 ? "REVERSE" : "off"));
        telemetry.addData("reverse mode", reverseMode ? "YES" : "no");
        telemetry.update();
    }

    private void startPathFromCurrent(double[] target, double headingDeg) {
        Pose current = follower.pose();
        Pose end = new Pose(target[0], target[1], Math.toRadians(headingDeg));
        Path path = line(current, end).linear(current, end);

        goToPose = true;
        turning = false;
        finalDrive = false;
        autoShoot = false;
        headingReached = false;
        manualShoot = false;
        usingPath = true;
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        if (leftIntake != null) leftIntake.setPower(0);
        if (rightIntake != null) rightIntake.setPower(0);
        follower.follow(path);
    }

    private void drive(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
    }

    @Override
    public void stop() {
        follower.stop();
        follower.update();
        intake.setPower(0);
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        if (leftIntake != null) leftIntake.setPower(0);
        if (rightIntake != null) rightIntake.setPower(0);
    }

    private double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
    }

    private double mapStick(double stickAbs, double startSpeed, double maxSpeed) {
        if (stickAbs < 0.08) return 0;
        double t = (stickAbs - 0.08) / (1.0 - 0.08);
        return startSpeed + t * (maxSpeed - startSpeed);
    }

    private double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }
}