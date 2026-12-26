package org.firstinspires.ftc.teamcode.pedro;

import org.firstinspires.ftc.teamcode.pedro.Constants;
import com.pedropathing.follower.Follower;
import com.pedropathing.math.Pose;
import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.DcMotorSimple;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;

@TeleOp(name = "BioBuzz Live PIDF Tunerv2", group = "StarterBot")
public class BiobuzzLivePIDFTunerv2 extends OpMode {

    private Follower follower;
    private DcMotorEx launcher;
    private DcMotor intake;
    private CRServo windmillCR;

    // Start pose forced to 0,0
    private final Pose START_POSE = new Pose(0, 0, 0);

    // Live tunable values
    private double currentRPM = 2000;          // starting RPM
    private final double MAX_RPM = 3000;       // maximum RPM
    private double currentP = 23.0;
    private double currentI = 0.0;
    private double currentD = 0.0;
    private double currentF = 10.0;

    // Windmill power (live tunable on gamepad 2)
    private double windmillPower = 0.1;        // starting value
    private final double WINDMILL_MIN = 0.1;
    private final double WINDMILL_MAX = 1.0;
    private final double WINDMILL_STEP = 0.1;

    private final double TICKS_PER_REV = 28;
    private final double STICK_DEADBAND = 0.08;
    private final double MANUAL_DRIVE_POWER = 0.45;

    // Edge detection so each click only changes once
    private boolean leftBumperWasPressed = false;
    private boolean rightBumperWasPressed = false;
    private boolean yWasPressed = false;
    private boolean xWasPressed = false;
    private boolean aWasPressed = false;
    private boolean bWasPressed = false;
    private boolean dpadUpWasPressed = false;
    private boolean dpadDownWasPressed = false;
    private boolean dpadLeftWasPressed = false;
    private boolean dpadRightWasPressed = false;

    // Gamepad 2 edge detection for windmill
    private boolean gp2YWasPressed = false;
    private boolean gp2XWasPressed = false;

    @Override
    public void init() {
        follower = Constants.create(hardwareMap);
        follower.setPose(START_POSE);

        launcher = hardwareMap.get(DcMotorEx.class, "launcher");
        launcher.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);
        launcher.setMode(DcMotor.RunMode.STOP_AND_RESET_ENCODER);
        launcher.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        applyPIDF();

        intake = hardwareMap.get(DcMotor.class, "intake");
        intake.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.BRAKE);

        try {
            windmillCR = hardwareMap.get(CRServo.class, "windmillservo");
        } catch (Exception e) {
            windmillCR = null;
        }

        telemetry.addLine("Live PIDF Tuner Ready");
        telemetry.addLine("Start RPM = 2000   Max RPM = 3000");
        telemetry.addLine("Left/Right Bumper = RPM ±10");
        telemetry.addLine("Y/X = P ±1   A/B = I ±1");
        telemetry.addLine("Dpad Up/Down = D ±1");
        telemetry.addLine("Dpad Left/Right = F ±1");
        telemetry.addLine("GP2 Y/X = Windmill ±0.1 (0.1–1.0)");
        telemetry.addLine("Right Trigger = Apply current values");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---------- Manual drive ----------
        double forward = -deadband(gamepad1.left_stick_y) * MANUAL_DRIVE_POWER;
        double strafe  =  deadband(gamepad1.left_stick_x) * MANUAL_DRIVE_POWER;
        double turn    =  deadband(gamepad1.right_stick_x) * 0.6;
        follower.manual(forward, strafe, turn);
        follower.update();

        // ---------- Button edge detection & adjustments (gamepad 1) ----------
        // RPM
        if (gamepad1.left_bumper && !leftBumperWasPressed) {
            currentRPM = Math.min(MAX_RPM, currentRPM + 10);
        }
        leftBumperWasPressed = gamepad1.left_bumper;

        if (gamepad1.right_bumper && !rightBumperWasPressed) {
            currentRPM = Math.max(0, currentRPM - 10);
        }
        rightBumperWasPressed = gamepad1.right_bumper;

        // P
        if (gamepad1.y && !yWasPressed) {
            currentP += 1.0;
        }
        yWasPressed = gamepad1.y;

        if (gamepad1.x && !xWasPressed) {
            currentP = Math.max(0, currentP - 1.0);
        }
        xWasPressed = gamepad1.x;

        // I
        if (gamepad1.a && !aWasPressed) {
            currentI += 1.0;
        }
        aWasPressed = gamepad1.a;

        if (gamepad1.b && !bWasPressed) {
            currentI = Math.max(0, currentI - 1.0);
        }
        bWasPressed = gamepad1.b;

        // D
        if (gamepad1.dpad_up && !dpadUpWasPressed) {
            currentD += 1.0;
        }
        dpadUpWasPressed = gamepad1.dpad_up;

        if (gamepad1.dpad_down && !dpadDownWasPressed) {
            currentD = Math.max(0, currentD - 1.0);
        }
        dpadDownWasPressed = gamepad1.dpad_down;

        // F
        if (gamepad1.dpad_left && !dpadLeftWasPressed) {
            currentF += 1.0;
        }
        dpadLeftWasPressed = gamepad1.dpad_left;

        if (gamepad1.dpad_right && !dpadRightWasPressed) {
            currentF = Math.max(0, currentF - 1.0);
        }
        dpadRightWasPressed = gamepad1.dpad_right;

        // ---------- Windmill power on gamepad 2 ----------
        if (gamepad2.y && !gp2YWasPressed) {
            windmillPower = Math.min(WINDMILL_MAX, windmillPower + WINDMILL_STEP);
        }
        gp2YWasPressed = gamepad2.y;

        if (gamepad2.x && !gp2XWasPressed) {
            windmillPower = Math.max(WINDMILL_MIN, windmillPower - WINDMILL_STEP);
        }
        gp2XWasPressed = gamepad2.x;

        // ---------- Apply current values on Right Trigger ----------
        if (gamepad1.right_trigger > 0.3) {
            applyPIDF();
            double tps = currentRPM * TICKS_PER_REV / 60.0;
            launcher.setVelocity(tps);
            if (windmillCR != null) windmillCR.setPower(-windmillPower);   // negative = original direction
        } else {
            launcher.setVelocity(0);
            if (windmillCR != null) windmillCR.setPower(0);
        }

        // ---------- Telemetry ----------
        Pose current = follower.pose();
        double liveRPM = launcher.getVelocity() * 60.0 / TICKS_PER_REV;

        telemetry.clearAll();
        telemetry.addData("X", "%.2f", current.x());
        telemetry.addData("Y", "%.2f", current.y());
        telemetry.addData("Heading", "%.1f", Math.toDegrees(current.heading()));
        telemetry.addLine("----------------");
        telemetry.addData("RPM (set)", "%.0f", currentRPM);
        telemetry.addData("RPM (live)", "%.0f", liveRPM);
        telemetry.addData("Max RPM", "%.0f", MAX_RPM);
        telemetry.addData("P", "%.1f", currentP);
        telemetry.addData("I", "%.1f", currentI);
        telemetry.addData("D", "%.1f", currentD);
        telemetry.addData("F", "%.1f", currentF);
        telemetry.addData("Windmill Power", "%.1f", windmillPower);
        telemetry.addLine("Right Trigger = Apply");
        telemetry.addLine("GP2 Y/X = Windmill ±0.1");
        telemetry.update();
    }

    private void applyPIDF() {
        launcher.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                new PIDFCoefficients(currentP, currentI, currentD, currentF));
    }

    private double deadband(double v) {
        return Math.abs(v) < STICK_DEADBAND ? 0 : v;
    }

    @Override
    public void stop() {
        follower.stop();
        launcher.setVelocity(0);
        if (windmillCR != null) windmillCR.setPower(0);
        intake.setPower(0);
    }
}