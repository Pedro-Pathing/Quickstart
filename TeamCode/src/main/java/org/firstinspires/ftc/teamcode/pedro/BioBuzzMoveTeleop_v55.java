package org.firstinspires.ftc.teamcode.pedro;

import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.pedropathing.paths.Path;
import static com.pedropathing.api.Paths.*;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.hardware.Servo;

@TeleOp(name = "BioBuzzMoveTeleop_v55", group = "StarterBot")
public class BioBuzzMoveTeleop_v55 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;
    private Servo leftIntake;

    private final Pose FALLBACK_START = new Pose(26.21, 87.39, Math.toRadians(86.97));

    private final double[] G2_B     = {-82.81, -43.33};
    private final double[] G2_Y     = {-84.67, -15.8};
    private final double[] G2_A     = {-76.03, 74.86};
    private final double[] G2_X     = {-82.43, 55.03};
    private final double[] G2_RB    = {-84.26, 17.52};

    private final double G2_B_H     = 226.0;
    private final double G2_Y_H     = 210.60;
    private final double G2_A_H     = 131.90;
    private final double G2_X_H     = 147.20;
    private final double G2_RB_H    = 179.80;

    private final double[] G2_DPAD_DOWN  = {82.85, -45.87};
    private final double[] G2_DPAD_UP    = {84.67, -15.8};
    private final double[] G2_DPAD_LEFT  = {76.03, 74.86};
    private final double[] G2_DPAD_RIGHT = {82.43, 55.03};
    private final double[] G2_LB         = {84.26, 17.52};

    private final double G2_DPAD_DOWN_H  = 313.6;
    private final double G2_DPAD_UP_H    = 332.2;
    private final double G2_DPAD_LEFT_H  = 41.9;
    private final double G2_DPAD_RIGHT_H = 31.5;
    private final double G2_LB_H         = 358.5;

    private final double[][] ALL_SPOTS = {
            G2_X, G2_Y, G2_A, G2_B, G2_RB,
            G2_DPAD_DOWN, G2_DPAD_UP, G2_DPAD_LEFT, G2_DPAD_RIGHT, G2_LB
    };
    private final double[] ALL_HEADINGS = {
            G2_X_H, G2_Y_H, G2_A_H, G2_B_H, G2_RB_H,
            G2_DPAD_DOWN_H, G2_DPAD_UP_H, G2_DPAD_LEFT_H, G2_DPAD_RIGHT_H, G2_LB_H
    };

    private final double[] ALL_RPMS = {
            2450, 2450, 2490, 2600, 2430,
            2460, 2460, 2490, 2530, 2430
    };

    public final double ARRIVE_DISTANCE = 0.6;
    public final double HEADING_TOLERANCE = 0.4;
    public final double TURN_POWER = 0.25;
    public final double FINAL_DRIVE_POWER = 0.12;

    public final double HOLD_REVERSE_RPM = -400;
    public final double TICKS_PER_REV = 28;

    public final double LAUNCHER_KP = 26.0;
    public final double LAUNCHER_KI = 0.0;
    public final double LAUNCHER_KD = 0.0;
    public final double LAUNCHER_KF = 13.0;

    public final long WINDMILL_DELAY_MS = 1000;
    public final long SHOOT_DURATION_MS = 5000;

    public final double ARM_DOWN = 0.56;
    public final double ARM_UP = 0.02;

    public final double MAX_DRIVE_SPEED = 1.00;
    public final double MAX_STRAFE_SPEED = 0.50;

    public final double SHOOT_INTAKE_POWER = 0.5;
    public final double LEFT_TRIGGER_INTAKE_POWER = 1.0;

    private double[] activeTarget = G2_X;
    private double activeHeadingDeg = G2_X_H;
    private double activeRpm = 2700;

    private boolean usingPath = false;
    private boolean finalDrive = false;
    private boolean turning = false;
    private boolean autoShoot = false;
    private boolean manualShoot = false;
    private long shootStartMs = 0;
    private long manualShootStartMs = 0;

    private boolean g1XWas = false;
    private Pose startPoseUsed;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);

        if (PoseStorage.currentPose != null &&
                (Math.abs(PoseStorage.currentPose.x()) > 1 || Math.abs(PoseStorage.currentPose.y()) > 1)) {
            startPoseUsed = PoseStorage.currentPose;
        } else {
            startPoseUsed = FALLBACK_START;
        }

        follower.setPose(startPoseUsed);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(LAUNCHER_KP, LAUNCHER_KI, LAUNCHER_KD, LAUNCHER_KF));
        launcher.setVelocity(0);

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        leftIntake = hardwareMap.get(Servo.class, "leftintake");
        leftIntake.setPosition(ARM_UP);
    }

    @Override
    public void start() {
        follower.setPose(startPoseUsed);
        follower.update();
    }

    @Override
    public void loop() {
        follower.update();
        Pose current = follower.pose();
        double currentHeadingDeg = Math.toDegrees(current.heading());

        if (gamepad1.x && !g1XWas) {
            int nearest = findNearestSpot(current.x(), current.y());
            activeTarget = ALL_SPOTS[nearest];
            activeHeadingDeg = ALL_HEADINGS[nearest];
            activeRpm = ALL_RPMS[nearest];
            startPathFromCurrent(activeTarget, activeHeadingDeg);
        }
        g1XWas = gamepad1.x;

        if (Math.abs(gamepad1.left_stick_y) > 0.15 ||
                Math.abs(gamepad1.left_stick_x) > 0.15 ||
                Math.abs(gamepad1.right_stick_x) > 0.15) {
            usingPath = false;
            finalDrive = false;
            turning = false;
            autoShoot = false;
            manualShoot = false;
            launcher.setVelocity(0);
            if (windmillCR != null) windmillCR.setPower(0);
            intake.setPower(0);
            drive(0, 0, 0);
        }

        double dx = activeTarget[0] - current.x();
        double dy = activeTarget[1] - current.y();
        double distance = Math.hypot(dx, dy);
        double headingErrorDeg = wrapDeg(activeHeadingDeg - currentHeadingDeg);

        if (usingPath) {
            if (!follower.isBusy()) {
                usingPath = false;
                finalDrive = true;
                drive(0, 0, 0);
            }
        } else if (finalDrive) {
            if (distance <= ARRIVE_DISTANCE) {
                finalDrive = false;
                turning = true;
                drive(0, 0, 0);
            } else {
                double headingRad = Math.toRadians(currentHeadingDeg);
                double forward = (dx * Math.cos(headingRad) + dy * Math.sin(headingRad));
                double strafe  = (-dx * Math.sin(headingRad) + dy * Math.cos(headingRad));
                double mag = Math.hypot(forward, strafe);
                if (mag > 0.01) {
                    forward = (forward / mag) * FINAL_DRIVE_POWER;
                    strafe  = (strafe / mag) * 0.35;
                }
                drive(forward, strafe, 0);
            }
        } else if (turning) {
            if (Math.abs(headingErrorDeg) < HEADING_TOLERANCE) {
                turning = false;
                autoShoot = true;
                shootStartMs = System.currentTimeMillis();
                drive(0, 0, 0);
            } else {
                double turn = Math.signum(headingErrorDeg) * TURN_POWER;
                drive(0, 0, turn);
            }
        } else if (!autoShoot && !manualShoot) {
            double rawForward = deadband(gamepad1.left_stick_y);
            double rawStrafe  = deadband(gamepad1.left_stick_x);
            double turn       = -deadband(gamepad1.right_stick_x);
            double forward = -rawForward * MAX_DRIVE_SPEED;
            double strafe  = -rawStrafe  * MAX_STRAFE_SPEED;
            drive(forward, strafe, turn);
        }

        if ((usingPath || finalDrive || turning) && !autoShoot && !manualShoot) {
            double holdTps = HOLD_REVERSE_RPM * TICKS_PER_REV / 60.0;
            launcher.setVelocity(holdTps);
            if (windmillCR != null) windmillCR.setPower(0.15);
            intake.setPower(0);
        }

        if (autoShoot) {
            long elapsed = System.currentTimeMillis() - shootStartMs;
            if (elapsed >= SHOOT_DURATION_MS) {
                autoShoot = false;
                launcher.setVelocity(0);
                if (windmillCR != null) windmillCR.setPower(0);
                intake.setPower(0);
            } else {
                double tps = activeRpm * TICKS_PER_REV / 60.0;
                launcher.setVelocity(tps);
                if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                    windmillCR.setPower(-0.4);
                }
                intake.setPower(SHOOT_INTAKE_POWER);
            }
        }

        if (gamepad1.right_trigger > 0.3 && !autoShoot && !usingPath && !finalDrive && !turning) {
            if (!manualShoot) {
                manualShoot = true;
                manualShootStartMs = System.currentTimeMillis();
            }
            long elapsed = System.currentTimeMillis() - manualShootStartMs;
            double tps = 2700 * TICKS_PER_REV / 60.0;
            launcher.setVelocity(tps);
            if (elapsed >= WINDMILL_DELAY_MS && windmillCR != null) {
                windmillCR.setPower(-0.3);
            }
            intake.setPower(SHOOT_INTAKE_POWER);
        } else if (manualShoot) {
            manualShoot = false;
            launcher.setVelocity(0);
            if (windmillCR != null) windmillCR.setPower(0);
            intake.setPower(0);
        }

        if (!autoShoot && !manualShoot && !usingPath && !finalDrive && !turning) {
            if (gamepad1.dpad_down) {
                intake.setPower(-1.0);
                if (windmillCR != null) windmillCR.setPower(0.30);
            } else if (gamepad1.left_trigger > 0.3) {
                intake.setPower(LEFT_TRIGGER_INTAKE_POWER);
                if (windmillCR != null) windmillCR.setPower(0);
            } else {
                intake.setPower(0);
                if (windmillCR != null) windmillCR.setPower(0);
            }
        }

        if (gamepad1.left_bumper) {
            leftIntake.setPosition(ARM_DOWN);
        } else {
            leftIntake.setPosition(ARM_UP);
        }

        boolean showDetail = usingPath || finalDrive || turning || autoShoot || manualShoot;
        if (showDetail) {
            PIDFCoefficients pidf = launcher.getPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER);
            double liveRpm = launcher.getVelocity() * 60.0 / TICKS_PER_REV;
            double windmillPower = (windmillCR != null) ? windmillCR.getPower() : 0;
            double intakePower = intake.getPower();

            telemetry.addLine("--- EXPECTED ---");
            telemetry.addData("Target X", "%.2f", activeTarget[0]);
            telemetry.addData("Target Y", "%.2f", activeTarget[1]);
            telemetry.addData("Target Heading", "%.1f", activeHeadingDeg);
            telemetry.addData("Target RPM", "%.0f", (autoShoot || manualShoot) ? activeRpm : HOLD_REVERSE_RPM);
            telemetry.addData("Target Intake", "%.2f", (autoShoot || manualShoot) ? SHOOT_INTAKE_POWER : 0.0);
            telemetry.addData("Target Windmill", "%.2f", (autoShoot || manualShoot) ? -0.30 : 0.15);

            telemetry.addLine("--- ACTUAL ---");
            telemetry.addData("Actual X", "%.2f", current.x());
            telemetry.addData("Actual Y", "%.2f", current.y());
            telemetry.addData("Actual Heading", "%.1f", currentHeadingDeg);
            telemetry.addData("Actual RPM", "%.0f", liveRpm);
            telemetry.addData("Actual Intake", "%.2f", intakePower);
            telemetry.addData("Actual Windmill", "%.2f", windmillPower);
        } else {
            telemetry.addData("X", "%.2f", current.x());
            telemetry.addData("Y", "%.2f", current.y());
            telemetry.addData("Heading", "%.1f", currentHeadingDeg);
        }

        telemetry.addData("Phase", usingPath ? "PATH" : (finalDrive ? "FINAL" : (turning ? "TURN" : (autoShoot ? "AUTO SHOOT" : (manualShoot ? "MANUAL SHOOT" : "idle")))));
        telemetry.addData("Live RPM", "%.0f", launcher.getVelocity() * 60.0 / TICKS_PER_REV);
        telemetry.update();
    }

    private int findNearestSpot(double x, double y) {
        int best = 0;
        double bestDist = Double.MAX_VALUE;
        for (int i = 0; i < ALL_SPOTS.length; i++) {
            double d = Math.hypot(ALL_SPOTS[i][0] - x, ALL_SPOTS[i][1] - y);
            if (d < bestDist) {
                bestDist = d;
                best = i;
            }
        }
        return best;
    }

    private void startPathFromCurrent(double[] target, double headingDeg) {
        Pose current = follower.pose();
        Pose end = new Pose(target[0], target[1], Math.toRadians(headingDeg));
        Path path = line(current, end).linear(current, end);

        usingPath = true;
        finalDrive = false;
        turning = false;
        autoShoot = false;
        manualShoot = false;
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
        follower.follow(path);
    }

    private void drive(double forward, double strafe, double turn) {
        follower.manual(forward, strafe, turn);
    }

    private double deadband(double v) {
        return Math.abs(v) < 0.08 ? 0 : v;
    }

    private double wrapDeg(double d) {
        while (d > 180) d -= 360;
        while (d < -180) d += 360;
        return d;
    }

    @Override
    public void stop() {
        follower.stop();
        intake.setPower(0);
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
    }
}