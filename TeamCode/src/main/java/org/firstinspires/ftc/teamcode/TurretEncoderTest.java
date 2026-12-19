package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.eventloop.opmode.OpMode;
import com.qualcomm.robotcore.eventloop.opmode.TeleOp;
import com.qualcomm.robotcore.hardware.AnalogInput;



/**
 * Tests the absolute (analog) bore encoder on the turret.
 *
 * The encoder gear (1) drives the turret gear (2.75), so the encoder turns 2.75x for every
 * turret revolution. One encoder revolution (0-360 deg) is only 360 / 2.75 = 130.9 deg of turret.
 *
 * The turret's 0 degree reference (an absolute encoder angle) is saved to a file on the Robot
 * Controller, so 0 stays the same across power cycles. Because the encoder only covers 130.9 deg
 * of turret per revolution, the turret must start within +/-65 deg of the saved zero.
 *
 * Gamepad 1:
 *   D-Pad Left / Right : turn turret -10 / +10 deg
 *   D-Pad Up / Down    : max turret power +/- 0.05
 *   B                  : return turret to 0 deg
 *   X                  : set 0 deg at the current position and save it
 *   Y                  : flip the encoder direction and save it. Only one setting is stable: if the turret spins
 *                      in circles after a D-pad press, press Y again. Y does NOT change which way D-pad turns.
 */
@TeleOp(name = "Turret Encoder Test", group = "Test")
public class TurretEncoderTest extends OpMode {

    // Name of the analog port in the Robot Configuration the encoder signal is plugged into.
    private static final String ENCODER_NAME = "turretEncoder";
    // Encoder gear teeth : turret gear teeth = 1 : 2.75, so the encoder spins 2.75x faster.
    private static final double ENCODER_PER_TURRET = 2.75;
    private static final double STEP_DEG = 10.0;
    private static final double TOLERANCE_DEG = 1.0;
    // Power per degree of error, before clamping to testPower.
    private static final double KP = 0.02;
    private static final double MIN_POWER = 0.08;

    private Turret turret;
    private AnalogInput encoder;

    private double testPower = Turret.DEFAULT_TURRET_POWER;
    private double direction = 1.0;

    private double lastEncoderDeg;
    // Encoder degrees (unwrapped) relative to the saved zero.
    private double encoderFromZeroDeg = 0;
    // Saved absolute encoder angle (0-360) that is turret 0 deg.
    private double zeroEncoderDeg = 0;
    private double targetDeg = 0;
    private boolean lastUp, lastDown, lastLeft, lastRight, lastX, lastY;

    @Override
    public void init() {
        turret = new Turret(hardwareMap);
        encoder = hardwareMap.get(AnalogInput.class, ENCODER_NAME);

        lastEncoderDeg = readEncoderDegrees();
        if (!loadZero()) {
            // First run: current position becomes the saved 0.
            zeroEncoderDeg = lastEncoderDeg;
            saveZero();
        }
        encoderFromZeroDeg = wrap180(lastEncoderDeg - zeroEncoderDeg);
        targetDeg = getTurretDegrees();

        telemetry.addLine("Turret Encoder Test ready");
        telemetry.addData("Turret angle (deg)", "%.2f", getTurretDegrees());
        telemetry.addLine("Dpad L/R: +/-10 deg | Dpad U/D: power | B: go to 0 | X: set 0 | Y: flip direction");
        telemetry.update();
    }

    @Override
    public void loop() {
        // ---- Encoder tracking (unwrap across the 0/360 wrap) ----
        double encoderDeg = readEncoderDegrees();
        encoderFromZeroDeg += wrap180(encoderDeg - lastEncoderDeg);
        lastEncoderDeg = encoderDeg;

        // ---- Inputs ----
        if (gamepad1.dpad_up && !lastUp) testPower = Math.min(1.0, testPower + 0.05);
        if (gamepad1.dpad_down && !lastDown) testPower = Math.max(0.05, testPower - 0.05);
        if (gamepad1.dpad_left && !lastLeft) targetDeg -= STEP_DEG;
        if (gamepad1.dpad_right && !lastRight) targetDeg += STEP_DEG;
        if (gamepad1.b) targetDeg = 0;
        if (gamepad1.x && !lastX) {
            zeroEncoderDeg = encoderDeg;
            encoderFromZeroDeg = 0;
            targetDeg = 0;
            saveZero();
        }
        if (gamepad1.y && !lastY) {
            direction = -direction;
            targetDeg = getTurretDegrees();
            saveZero();
        }
        lastUp = gamepad1.dpad_up;
        lastDown = gamepad1.dpad_down;
        lastLeft = gamepad1.dpad_left;
        lastRight = gamepad1.dpad_right;
        lastX = gamepad1.x;
        lastY = gamepad1.y;

        // ---- Move to target ----
        double turretDeg = getTurretDegrees();
        double error = targetDeg - turretDeg;
        if (Math.abs(error) <= TOLERANCE_DEG) {
            turret.stop();
        } else {
            double power = Math.max(MIN_POWER, Math.min(testPower, Math.abs(error) * KP));
            turret.turn(Math.signum(error) * power);
        }

        telemetry.addData("Turret angle (deg)", "%.2f", turretDeg);
        telemetry.addData("Target (deg)", "%.2f", targetDeg);
        telemetry.addData("Turret revolutions", "%.3f", turretDeg / 360.0);
        telemetry.addLine("--- raw ---");
        telemetry.addData("Encoder angle (deg, 0-360)", "%.2f", encoderDeg);
        telemetry.addData("Saved zero (encoder deg)", "%.2f", zeroEncoderDeg);
        telemetry.addData("Encoder voltage", "%.3f V", encoder.getVoltage());
        telemetry.addData("Max power", "%.2f", testPower);
        telemetry.addData("Direction", direction > 0 ? "normal" : "flipped");
        telemetry.update();
    }

    private double getTurretDegrees() {
        return direction * encoderFromZeroDeg / ENCODER_PER_TURRET;
    }

    /** Absolute encoder angle in degrees, 0-360, from the analog voltage. */
    private double readEncoderDegrees() {
        return encoder.getVoltage() / encoder.getMaxVoltage() * 360.0;
    }

    /** Wraps an angle difference into [-180, 180]. */
    private static double wrap180(double deg) {
        while (deg > 180) deg -= 360;
        while (deg < -180) deg += 360;
        return deg;
    }

    private void saveZero() {
        TurretZero.save(zeroEncoderDeg, direction);
    }

    private boolean loadZero() {
        TurretZero saved = TurretZero.load();
        if (saved == null) return false;
        zeroEncoderDeg = saved.zeroEncoderDeg;
        direction = saved.direction;
        return true;
    }

    @Override
    public void stop() {
        if (turret != null) turret.stop();
    }
}
