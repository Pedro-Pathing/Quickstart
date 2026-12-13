package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.util.ElapsedTime;

/**
 * Manual PID tuner for turret angle control, using the absolute analog bore encoder
 * (encoder gear : turret gear = 1 : 2.75). Same angle convention as TurretTrackerTeleop:
 * 0 = straight forward at init, counter-clockwise positive, never past +/- LIMIT_DEG.
 * Point the turret straight forward before pressing INIT/START (Back re-zeroes it).
 *
 * The controller is: power = kP*error + kI*integral - kD*velocity + kS*sign(error), clipped to
 * max power. The D term acts on measured velocity (no kick when the target jumps).
 *
 * Gamepad 1:
 *   D-Pad Left/Right : select kP, kI, kD, kS, MaxPower
 *   D-Pad Up/Down    : increase / decrease the selected value by the step size
 *   LB / RB          : step size smaller / larger (x0.1 / x10)
 *   A                : go to +STEP_DEG      B : go to -STEP_DEG      X : go to 0
 *   Y                : change the test step size (cycles 15 / 30 / 60 / 90 deg)
 *   LT / RT (hold)   : jog the turret by hand (counter-clockwise / clockwise), PID off
 *   Start            : hold-off: disable the controller and stop the turret
 *   Back             : zero the angle here / reset gains to the values at init
 *                      (Back = zero angle, Back + LB = reset gains)
 *
 * Tuning order: kS (smallest value that just starts the turret moving) -> kP (fast but little
 * overshoot) -> kD (to damp overshoot/oscillation) -> kI only if it stops short of the target.
 * Watch overshoot, settle time and oscillation in the telemetry.
 */
@TeleOp(name = "Turret PID Tuner", group = "Test")
public class TurretPIDTuner extends OpMode {

    private static final String ENCODER_NAME = "turretEncoder";
    private static final double ENCODER_PER_TURRET = 2.75;
    private static final double ENCODER_DIRECTION = 1.0; // keep equal to TurretTrackerTeleop
    private static final double MOTOR_DIRECTION = -1.0;  // +power = CW/right (Turret.turnClockwise), -power = CCW/left

    private static final double LIMIT_DEG = TurretTracker.DEFAULT_TURRET_LIMIT_DEG; // ±175° (350° soft)
    private static final double HARD_LIMIT_DEG = TurretTracker.DEFAULT_TURRET_HARD_CUTOFF_DEG; // ±180° (360° max)
    private static final double SETTLE_TOLERANCE_DEG = 2.0;
    private static final double SETTLE_HOLD_MS = 200;
    private static final double I_ZONE_DEG = TurretTracker.DEFAULT_I_ZONE_DEG;
    private static final double I_MAX_POWER = TurretTracker.DEFAULT_I_MAX_POWER;
    private static final double[] STEP_SIZES_DEG = {15, 30, 60, 90};

    private static final String[] NAMES = {"kP", "kI", "kD", "kS", "MaxPower"};

    private Turret turret;
    private AnalogInput encoder;

    // Default gains pulled directly from TurretTracker so tuned values map 1-to-1 into TeleOp
    private final double[] gain = {
            TurretTracker.DEFAULT_KP,
            TurretTracker.DEFAULT_KI,
            TurretTracker.DEFAULT_KD,
            TurretTracker.DEFAULT_KS,
            TurretTracker.DEFAULT_MAX_POWER
    };
    private final double[] initial = new double[5];
    private int selected = 0;
    private double step = 0.01;
    private int stepIndex = 1;

    // Angle tracking
    private double lastEncoderDeg, unwrappedEncoderDeg, zeroEncoderDeg;
    private double angle, velocity, lastAngle;
    private final ElapsedTime dtTimer = new ElapsedTime();

    // Controller state
    private double target = 0;
    private double integral = 0;
    private boolean enabled = true;
    private double power = 0;

    // Step-response metrics
    private final ElapsedTime stepTimer = new ElapsedTime();
    private double stepStartAngle = 0;
    private double peakOvershoot = 0;
    private double settleMs = -1;
    private double withinSince = -1;

    private boolean lastUp, lastDown, lastLeft, lastRight, lastLb, lastRb, lastA, lastB, lastX, lastY, lastBack;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);
        lastEncoderDeg = readEncoderDegrees();
        unwrappedEncoderDeg = lastEncoderDeg;
        // Reference 0° to the turret's initial starting position (matching TurretTracker ±170° wire limit)
        zeroEncoderDeg = lastEncoderDeg;
        angle = 0.0;
        lastAngle = 0.0;
        target = 0.0;
        System.arraycopy(gain, 0, initial, 0, gain.length);
        dtTimer.reset();

        telemetry.addLine("Turret PID Tuner ready - point the turret straight forward");
        telemetry.addLine("Dpad L/R: select | Dpad U/D: change | LB/RB: step size");
        telemetry.addLine("A/B/X: go to +step/-step/0 | Y: test step size | LT/RT: jog | Start: off | Back: zero");
        telemetry.update();
    }

    @Override
    public void loop() {
        double dt = Math.max(dtTimer.seconds(), 1e-3);
        dtTimer.reset();
        updateAngle(dt);

        handleInput();

        boolean jogging = gamepad1.left_trigger > 0.1 || gamepad1.right_trigger > 0.1;
        if (gamepad1.start) {
            enabled = false;
        }

        if (jogging) {
            // Manual jog: counter-clockwise on LT, clockwise on RT. Respects the hard limits.
            double jog = gamepad1.left_trigger - gamepad1.right_trigger; // + = counter-clockwise
            if ((jog > 0 && angle >= HARD_LIMIT_DEG) || (jog < 0 && angle <= -HARD_LIMIT_DEG)) jog = 0;
            power = 0.5 * jog * MOTOR_DIRECTION;
            turret.turn(power);
            target = angle;
            integral = 0;
            enabled = true;
            resetMetrics();
        } else if (enabled) {
            power = computePower(dt);
            turret.turn(power);
            trackMetrics();
        } else {
            power = 0;
            turret.stop();
            integral = 0;
        }

        showTelemetry();
    }

    /** PID(+kS) on angle error, returns signed motor power (matches TurretTracker 1-to-1). */
    private double computePower(double dt) {
        double error = target - angle; // + = needs counter-clockwise
        if (Math.abs(error) <= SETTLE_TOLERANCE_DEG) {
            integral = 0;
            return 0.0;
        }

        if (Math.abs(error) < I_ZONE_DEG && gain[1] > 0) {
            integral += error * dt;
            double maxIntegral = I_MAX_POWER / gain[1];
            integral = Math.max(-maxIntegral, Math.min(maxIntegral, integral));
        } else {
            integral = 0;
        }

        double out = gain[0] * error + gain[1] * integral - gain[2] * velocity;
        if (Math.signum(out) != Math.signum(error)) {
            out = 0.0;
        } else if (Math.abs(out) > 1e-4 && gain[3] > 0.0) {
            out += gain[3] * Math.signum(out);
        }
        double max = gain[4];
        out = Math.max(-max, Math.min(max, out));

        // Never drive further past the hard limits
        if ((out > 0 && angle >= HARD_LIMIT_DEG) || (out < 0 && angle <= -HARD_LIMIT_DEG)) out = 0;
        return MOTOR_DIRECTION * out;
    }

    private void handleInput() {
        boolean up = gamepad1.dpad_up, down = gamepad1.dpad_down;
        boolean left = gamepad1.dpad_left, right = gamepad1.dpad_right;
        boolean lb = gamepad1.left_bumper, rb = gamepad1.right_bumper;
        boolean a = gamepad1.a, b = gamepad1.b, x = gamepad1.x, y = gamepad1.y, back = gamepad1.back;

        if (left && !lastLeft) selected = (selected + NAMES.length - 1) % NAMES.length;
        if (right && !lastRight) selected = (selected + 1) % NAMES.length;
        if (up && !lastUp) gain[selected] += step;
        if (down && !lastDown) gain[selected] = Math.max(0, gain[selected] - step);
        if (lb && !lastLb && !back) step = Math.max(0.0001, step / 10.0);
        if (rb && !lastRb) step = Math.min(10.0, step * 10.0);

        if (back && !lastBack) {
            if (lb) {
                System.arraycopy(initial, 0, gain, 0, gain.length);
            } else {
                zeroEncoderDeg = unwrappedEncoderDeg;
                angle = 0;
                lastAngle = 0;
                target = 0;
            }
        }

        double stepDeg = STEP_SIZES_DEG[stepIndex];
        if (y && !lastY) stepIndex = (stepIndex + 1) % STEP_SIZES_DEG.length;
        if (a && !lastA) setTarget(stepDeg);
        if (b && !lastB) setTarget(-stepDeg);
        if (x && !lastX) setTarget(0);

        lastUp = up; lastDown = down; lastLeft = left; lastRight = right;
        lastLb = lb; lastRb = rb; lastA = a; lastB = b; lastX = x; lastY = y; lastBack = back;
    }

    private void setTarget(double deg) {
        target = Math.max(-LIMIT_DEG, Math.min(LIMIT_DEG, deg));
        enabled = true;
        integral = 0;
        resetMetrics();
        stepStartAngle = angle;
    }

    private void resetMetrics() {
        stepTimer.reset();
        peakOvershoot = 0;
        settleMs = -1;
        withinSince = -1;
    }

    private void trackMetrics() {
        double travelDir = Math.signum(target - stepStartAngle);
        if (travelDir != 0) {
            peakOvershoot = Math.max(peakOvershoot, travelDir * (angle - target));
        }
        if (settleMs < 0) {
            if (Math.abs(target - angle) <= SETTLE_TOLERANCE_DEG) {
                if (withinSince < 0) withinSince = stepTimer.milliseconds();
                if (stepTimer.milliseconds() - withinSince >= SETTLE_HOLD_MS) {
                    settleMs = withinSince;
                }
            } else {
                withinSince = -1;
            }
        }
    }

    private void updateAngle(double dt) {
        double encoderDeg = readEncoderDegrees();
        double delta = encoderDeg - lastEncoderDeg;
        if (delta > 180) delta -= 360;
        if (delta < -180) delta += 360;
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = encoderDeg;

        angle = ENCODER_DIRECTION * (unwrappedEncoderDeg - zeroEncoderDeg) / ENCODER_PER_TURRET;
        double rawVelocity = (angle - lastAngle) / dt;
        velocity += 0.4 * (rawVelocity - velocity); // light smoothing so D isn't noisy
        lastAngle = angle;
    }

    private double readEncoderDegrees() {
        return encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
    }

    private void showTelemetry() {
        telemetry.addLine("=== GAINS (selected marked >) ===");
        for (int n = 0; n < NAMES.length; n++) {
            telemetry.addData((n == selected ? "> " : "  ") + NAMES[n], "%.4f", gain[n]);
        }
        telemetry.addData("Step size", step);
        telemetry.addData("Test step (Y)", "%.0f deg", STEP_SIZES_DEG[stepIndex]);
        telemetry.addLine("=== TURRET ===");
        telemetry.addData("Controller", enabled ? "ON" : "OFF (Start held)");
        telemetry.addData("Target", "%.1f deg", target);
        telemetry.addData("Angle", "%.2f deg", angle);
        telemetry.addData("Error", "%.2f deg", target - angle);
        telemetry.addData("Velocity", "%.1f deg/s", velocity);
        telemetry.addData("Power", "%.2f", power);
        telemetry.addLine("=== QUALITY ===");
        telemetry.addData("Overshoot", "%.2f deg", peakOvershoot);
        telemetry.addData("Settle time (ms)", settleMs < 0 ? "--" : String.format("%.0f", settleMs));
        telemetry.addLine("=== PASTE INTO TURRET CODE ===");
        telemetry.addData("Code", "kP=%.4f kI=%.4f kD=%.4f kS=%.4f maxPower=%.2f",
                gain[0], gain[1], gain[2], gain[3], gain[4]);
        telemetry.update();
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
