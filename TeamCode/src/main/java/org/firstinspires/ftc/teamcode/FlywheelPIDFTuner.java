package org.firstinspires.ftc.teamcode;

import com.acmerobotics.dashboard.FtcDashboard;
import com.acmerobotics.dashboard.config.Config;
import com.acmerobotics.dashboard.telemetry.MultipleTelemetry;
import com.qualcomm.robotcore.eventloop.opmode.LinearOpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.DcMotor;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.PIDFCoefficients;
import com.qualcomm.robotcore.util.ElapsedTime;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/**
 * Flywheel (shooter) velocity PIDF tuner. Shows on the Driver Station as "FlywheelTuner"
 * (group "Tuning").
 *
 * WHAT IT DOES
 *   - Live graphs in FTC Dashboard: connect to the robot's Wi-Fi and open
 *     http://192.168.43.1:8080/dash. Graph "Target RPM" vs "Actual RPM" together.
 *   - P, I, D, F, target and the step-test settings are public static fields, so they can
 *     be edited live in the Dashboard "Configuration" panel, or with the gamepad (below).
 *     Edited values stay until the robot app restarts. They are NOT saved to this file;
 *     copy the final numbers by hand.
 *   - All gains start at 0, matching TellyOp.
 *   - Measures max speed (left trigger) and suggests F = 32767 / max ticks per second.
 *   - Step test (A) flips the target between LOW_RPM and TARGET_RPM every STEP_PERIOD_SEC,
 *     to show how fast the wheel gets there and whether it overshoots.
 *   - "Recovery ms" = how long the wheel takes to get back within AT_SPEED_TOLERANCE_RPM
 *     after a new target or after a shot knocks it off speed.
 *   - Prints a "Paste into TellyOp" line with the current gains.
 *
 * Hardware used: shooterMotor (28 ticks/rev) and transferMotor (to feed real shots).
 *
 * TUNING ORDER (feedforward first, then feedback):
 *   1. F  - Hold LEFT TRIGGER ~3 s (robot safe, nothing in the shooter). It runs the
 *           wheel at full power and suggests F = 32767 / max ticks per second.
 *           Press Y to copy the suggestion into F.
 *   2. F  - Set P = I = D = 0. Hold RIGHT TRIGGER. Adjust F until actual RPM settles
 *           just under the target.
 *   3. P  - Turn on the STEP TEST (A). Raise P until the wheel reaches each step fast;
 *           back off if the line overshoots or wobbles.
 *   4. D  - Only if P overshoots: add a little D to damp it.
 *   5. I  - Usually leave at 0. Add a tiny amount only if there is a steady error left.
 *   6. Feed shots (hold B to run the transfer) and watch the "Recovery ms" number.
 *      Lower is better: that's how long the wheel takes to get back to speed.
 *
 * GAMEPAD (either controller):
 *   Right trigger (hold) : spin at TARGET_RPM
 *   Left trigger (hold)  : full power, measure max speed and suggest F
 *   A                    : toggle step test (alternates LOW_RPM <-> TARGET_RPM)
 *   B (hold)             : run transfer, to feed real shots
 *   Y                    : copy the suggested F into F
 *   D-pad left / right   : choose which value to edit (P, I, D, F, Target)
 *   D-pad up / down      : raise / lower the chosen value by the step size
 *                          (Target moves by step x 100 RPM)
 *   Bumpers  right/left  : step size x10 / /10
 *
 * When done, paste the "Paste into TellyOp" line into SHOOTER_PIDF in TellyOp.java.
 */
@Config
@TeleOp(name = "FlywheelTuner", group = "Tuning")
public class FlywheelPIDFTuner extends LinearOpMode {

    // ---- Live-editable in FTC Dashboard ----
    public static double P = 0.0;
    public static double I = 0.0;
    public static double D = 0.0;
    public static double F = 0.0;
    public static double TARGET_RPM = 4500;
    public static double LOW_RPM = 3000;          // lower speed used by the step test
    public static double STEP_PERIOD_SEC = 2.0;   // how long the step test holds each speed
    public static double AT_SPEED_TOLERANCE_RPM = 75;

    static final double SHOOTER_TICKS_PER_REV = 28.0;
    static final double TRANSFER_POWER = 1.0;

    private static final String[] FIELDS = {"P", "I", "D", "F", "Target"};

    static double rpmToTps(double rpm) { return rpm * SHOOTER_TICKS_PER_REV / 60.0; }
    static double tpsToRpm(double tps) { return tps * 60.0 / SHOOTER_TICKS_PER_REV; }

    @Override
    public void runOpMode() throws InterruptedException {
        telemetry = new MultipleTelemetry(telemetry, FtcDashboard.getInstance().getTelemetry());

        DcMotorEx shooter = hardwareMap.get(DcMotorEx.class, "shooterMotor");
        DcMotor transfer = hardwareMap.dcMotor.get("transferMotor");

        shooter.setMode(DcMotor.RunMode.RUN_USING_ENCODER);
        shooter.setZeroPowerBehavior(DcMotor.ZeroPowerBehavior.FLOAT);

        double appliedP = Double.NaN, appliedI = Double.NaN, appliedD = Double.NaN, appliedF = Double.NaN;

        int selected = 0;
        double stepSize = 1.0;
        boolean stepTest = false;
        double maxTps = 0;

        // Spin-up / recovery timing
        ElapsedTime stepTimer = new ElapsedTime();
        ElapsedTime settleTimer = new ElapsedTime();
        double lastCommandedRpm = 0;
        boolean wasAtSpeed = false;
        double lastSettleMs = 0;

        boolean lastA = false, lastY = false, lastUp = false, lastDown = false;
        boolean lastLeft = false, lastRight = false, lastRb = false, lastLb = false;

        telemetry.addLine("Ready. Open Dashboard at 192.168.43.1:8080/dash, then press START.");
        telemetry.update();
        waitForStart();
        stepTimer.reset();

        while (opModeIsActive()) {
            boolean a = gamepad1.a || gamepad2.a;
            boolean y = gamepad1.y || gamepad2.y;
            boolean b = gamepad1.b || gamepad2.b;
            boolean up = gamepad1.dpad_up || gamepad2.dpad_up;
            boolean down = gamepad1.dpad_down || gamepad2.dpad_down;
            boolean left = gamepad1.dpad_left || gamepad2.dpad_left;
            boolean right = gamepad1.dpad_right || gamepad2.dpad_right;
            boolean rb = gamepad1.right_bumper || gamepad2.right_bumper;
            boolean lb = gamepad1.left_bumper || gamepad2.left_bumper;
            boolean rt = gamepad1.right_trigger_pressed || gamepad2.right_trigger_pressed;
            boolean lt = gamepad1.left_trigger_pressed || gamepad2.left_trigger_pressed;

            // ---- Gamepad editing ----
            if (left && !lastLeft)   selected = (selected + FIELDS.length - 1) % FIELDS.length;
            if (right && !lastRight) selected = (selected + 1) % FIELDS.length;
            if (rb && !lastRb)       stepSize *= 10;
            if (lb && !lastLb)       stepSize /= 10;
            if (up && !lastUp)       adjust(selected, stepSize);
            if (down && !lastDown)   adjust(selected, -stepSize);
            if (a && !lastA)         { stepTest = !stepTest; stepTimer.reset(); }
            if (y && !lastY && maxTps > 0) F = 32767.0 / maxTps;

            lastA = a; lastY = y; lastUp = up; lastDown = down;
            lastLeft = left; lastRight = right; lastRb = rb; lastLb = lb;

            // ---- Push gains to the hub only when they change ----
            if (P != appliedP || I != appliedI || D != appliedD || F != appliedF) {
                shooter.setPIDFCoefficients(DcMotor.RunMode.RUN_USING_ENCODER,
                        new PIDFCoefficients(P, I, D, F));
                appliedP = P; appliedI = I; appliedD = D; appliedF = F;
            }

            // ---- Drive the flywheel ----
            String mode;
            double commandedRpm;
            // Raw power for the max-speed measurement: velocity mode with all-zero gains wouldn't move.
            DcMotor.RunMode wantedMode = lt ? DcMotor.RunMode.RUN_WITHOUT_ENCODER : DcMotor.RunMode.RUN_USING_ENCODER;
            if (shooter.getMode() != wantedMode) shooter.setMode(wantedMode);

            if (lt) {
                shooter.setPower(1.0);
                maxTps = Math.max(maxTps, shooter.getVelocity());
                commandedRpm = tpsToRpm(maxTps);
                mode = "MEASURING MAX (full power)";
            } else {
                if (stepTest) {
                    boolean high = ((int) (stepTimer.seconds() / STEP_PERIOD_SEC)) % 2 == 1;
                    commandedRpm = high ? TARGET_RPM : LOW_RPM;
                    mode = "STEP TEST";
                } else if (rt) {
                    commandedRpm = TARGET_RPM;
                    mode = "SPIN TO TARGET";
                } else {
                    commandedRpm = 0;
                    mode = "stopped";
                }
                shooter.setVelocity(rpmToTps(commandedRpm));
            }

            transfer.setPower(b ? TRANSFER_POWER : 0);

            double actualRpm = tpsToRpm(shooter.getVelocity());
            double errorRpm = commandedRpm - actualRpm;
            boolean atSpeed = commandedRpm > 0 && Math.abs(errorRpm) <= AT_SPEED_TOLERANCE_RPM;

            // Time to get to speed after a new command, or after a shot knocks it off speed
            if (commandedRpm != lastCommandedRpm || (wasAtSpeed && !atSpeed)) settleTimer.reset();
            if (atSpeed && !wasAtSpeed) lastSettleMs = settleTimer.milliseconds();
            lastCommandedRpm = commandedRpm;
            wasAtSpeed = atSpeed;

            // ---- Telemetry (numbers graph in Dashboard) ----
            telemetry.addData("Mode", mode);
            telemetry.addData("Target RPM", commandedRpm);
            telemetry.addData("Actual RPM", actualRpm);
            telemetry.addData("Error RPM", errorRpm);
            telemetry.addData("At speed", atSpeed);
            telemetry.addData("Recovery ms", lastSettleMs);
            telemetry.addLine();
            telemetry.addData("Editing", "%s  (step %s)", FIELDS[selected], stepSize);
            telemetry.addData("P / I / D / F", "%.3f / %.3f / %.3f / %.3f", P, I, D, F);
            telemetry.addData("Max RPM measured", tpsToRpm(maxTps));
            telemetry.addData("Suggested F (press Y)", maxTps > 0 ? 32767.0 / maxTps : 0);
            telemetry.addLine();
            telemetry.addData("Paste into TellyOp",
                    "new PIDFCoefficients(%.3f, %.3f, %.3f, %.3f)", P, I, D, F);
            telemetry.update();
        }

        shooter.setPower(0);
        transfer.setPower(0);
    }

    private static void adjust(int field, double delta) {
        switch (field) {
            case 0: P = Math.max(0, P + delta); break;
            case 1: I = Math.max(0, I + delta); break;
            case 2: D = Math.max(0, D + delta); break;
            case 3: F = Math.max(0, F + delta); break;
            case 4: TARGET_RPM = Math.max(0, TARGET_RPM + delta * 100); break;
        }
    }
}
