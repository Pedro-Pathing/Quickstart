package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Reads the absolute encoder and applies bounded, velocity-damped turret motor power. */
final class TurretAngleController {
    static final double SOFT_LIMIT_DEG = 175.0;
    static final double HARD_LIMIT_DEG = 180.0;
    static final double ZERO_TOLERANCE_DEG = 2.5;
    static final double KP = 0.016;
    static final double KD = 0.0020;
    static final double KS = 0.035;
    static final double MAX_POWER = 0.60;

    private static final double ENCODER_PER_TURRET = 2.75;
    private static final double VELOCITY_ALPHA = 0.25;

    private final Turret turret;
    private final AnalogInput encoder;
    private final double encoderDirection;
    private final double savedZeroAngle;
    private final double initialCounterclockwiseAngle;
    private boolean unwrappedAngleInitialized;
    private boolean calibrated;
    private boolean inverted;
    private boolean returningToZero;
    private double rawAngle;
    private double rawVoltage;
    private double unwrappedAngle;
    private double zeroEncoderAngle;
    private double angle = Double.NaN;
    private double velocity;
    private double power;

    TurretAngleController(HardwareMap hardwareMap, Turret turret) {
        this(hardwareMap, turret, Double.NaN);
    }

    TurretAngleController(HardwareMap hardwareMap, Turret turret, double autonomousTurretAngle) {
        this.turret = turret;
        // Autonomous and the encoder test use clockwise-positive angles.
        initialCounterclockwiseAngle = -autonomousTurretAngle;
        encoder = hardwareMap == null ? null : hardwareMap.tryGet(AnalogInput.class, "turretEncoder");
        TurretZero saved = encoder == null ? null : TurretZero.load();
        calibrated = saved != null && Double.isFinite(saved.zeroEncoderDeg);
        encoderDirection = -(calibrated ? saved.direction : TurretZero.DEFAULT_DIRECTION);
        savedZeroAngle = calibrated ? saved.zeroEncoderDeg : Double.NaN;
        update(0.02);
    }

    void update(double dt) {
        if (encoder == null) return;
        rawVoltage = encoder.getVoltage();
        double maxVoltage = encoder.getMaxVoltage();
        if (!Double.isFinite(rawVoltage) || !Double.isFinite(maxVoltage) || maxVoltage <= 0.0) {
            angle = Double.NaN;
            velocity = 0.0;
            return;
        }
        double sample = computeEncoderDegreesFromVoltage(rawVoltage, maxVoltage);
        if (unwrappedAngleInitialized) {
            unwrappedAngle += unwrapEncoderDeltaDeg(sample, rawAngle);
        } else {
            unwrappedAngle = sample;
            zeroEncoderAngle = calibrated
                    ? resolveZeroEncoderAngle(sample, savedZeroAngle, encoderDirection, initialCounterclockwiseAngle)
                    : sample;
            unwrappedAngleInitialized = true;
        }
        rawAngle = sample;
        double nextAngle = computeTurretAngleDeg(unwrappedAngle, zeroEncoderAngle, encoderDirection, ENCODER_PER_TURRET);
        velocity = hasAngle()
                ? VELOCITY_ALPHA * (nextAngle - angle) / Math.max(dt, 0.001) + (1.0 - VELOCITY_ALPHA) * velocity
                : 0.0;
        angle = nextAngle;
    }

    boolean calibrateZero() {
        update(0.02);
        if (!hasAngle()) return false;
        zeroEncoderAngle = unwrappedAngle;
        angle = 0.0;
        velocity = 0.0;
        calibrated = true;
        returningToZero = false;
        TurretZero.saveZero(rawAngle);
        return true;
    }

    // Keep the calibrated zero and the encoder's fractional turn. Only repair whole turns.
    double recoveryCandidate(double hiveBearing, double opticalError) {
        if (!calibrated || !hasAngle()) return Double.NaN;
        return resolveRecoveryAngle(rawAngle, zeroEncoderAngle, encoderDirection, hiveBearing, opticalError);
    }

    static double resolveRecoveryAngle(double raw, double zero, double direction,
                                       double hiveBearing, double opticalError) {
        // The camera reports clockwise error, whereas the turret angle is CCW positive.
        double expected = hiveBearing + opticalError;
        if (!Double.isFinite(expected) || !Double.isFinite(raw) || !Double.isFinite(zero)
                || Math.abs(direction) != 1.0 || Math.abs(opticalError) > 15.0
                || Math.abs(hiveBearing) > SOFT_LIMIT_DEG || Math.abs(expected) > SOFT_LIMIT_DEG) {
            return Double.NaN;
        }
        double resolvedZero = resolveZeroEncoderAngle(raw, zero, direction, expected);
        double candidate = computeTurretAngleDeg(raw, resolvedZero, direction, ENCODER_PER_TURRET);
        // Adjacent candidates are 130.9 degrees apart. Require a close, unique match.
        return Math.abs(candidate) <= SOFT_LIMIT_DEG && Math.abs(candidate - expected) <= 12.0
                ? candidate : Double.NaN;
    }

    void restoreEncoderTurn(double candidate) {
        if (!Double.isFinite(candidate) || Math.abs(candidate) > SOFT_LIMIT_DEG) return;
        stop();
        returningToZero = false;
        unwrappedAngle = zeroEncoderAngle + encoderDirection * candidate * ENCODER_PER_TURRET;
        angle = candidate;
        velocity = 0.0;
    }

    boolean hasAngle() { return Double.isFinite(angle); }
    boolean isCalibrated() { return calibrated; }
    double angle() { return angle; }
    double velocity() { return velocity; }
    double power() { return power; }
    boolean isInverted() { return inverted; }
    boolean atHardLimit() { return Math.abs(angle) >= HARD_LIMIT_DEG; }
    boolean isReturningToZero() { return returningToZero; }

    void toggleDirection() { inverted = !inverted; }
    void cancelReturnToZero() { returningToZero = false; }

    boolean requestReturnToZero() {
        returningToZero = hasAngle();
        return returningToZero;
    }

    void returnToZero(double limit, double slew, double dt) {
        returningToZero = hasAngle() && Math.abs(angle) > ZERO_TOLERANCE_DEG;
        if (returningToZero) {
            aim(angle, ZERO_TOLERANCE_DEG, limit, slew, dt, 0.0);
        } else {
            stop();
        }
    }

    void jog(double manualPower) {
        returningToZero = false;
        setPower(Math.max(-1.0, Math.min(1.0, manualPower)));
    }

    void aim(double error, double tolerance, double powerLimit, double slew, double dt, double feedforward) {
        double requested = computeAimPower(error, velocity, power, dt, tolerance, powerLimit, slew, inverted);
        if (feedforward != 0.0) {
            requested = Math.max(-powerLimit, Math.min(powerLimit, requested + feedforward));
        }
        setPower(requested);
    }

    void stop() {
        setPower(0.0);
    }

    private void setPower(double requested) {
        power = applySoftLimit(requested, angle, SOFT_LIMIT_DEG, inverted);
        if (turret != null) {
            if (power == 0.0) turret.stop();
            else turret.turn(power);
        }
    }

    void addTelemetry(Telemetry telemetry) {
        if (hasAngle()) {
            telemetry.addData("Turret encoder", "angle=%.1f° | raw=%.1f° | %.2f V", angle, rawAngle, rawVoltage);
        } else {
            telemetry.addData("Turret encoder", "UNAVAILABLE");
        }
    }

    static double computeEncoderDegreesFromVoltage(double voltage, double maxVoltage) {
        if (maxVoltage <= 0.0) return 0.0;
        return Math.max(0.0, Math.min(maxVoltage, voltage)) / maxVoltage * 360.0;
    }

    static double unwrapEncoderDeltaDeg(double current, double previous) {
        double delta = (current - previous) % 360.0;
        if (!Double.isFinite(delta)) return 0.0;
        if (delta > 180.0) return delta - 360.0;
        if (delta < -180.0) return delta + 360.0;
        return delta;
    }

    static double resolveZeroEncoderAngle(double sample, double savedZero, double direction, double referenceAngle) {
        // Without a handoff the turret starts within half an encoder revolution of forward.
        double expectedTravel = Double.isFinite(referenceAngle) ? direction * referenceAngle * ENCODER_PER_TURRET : 0.0;
        double travel = expectedTravel + unwrapEncoderDeltaDeg(sample, savedZero + expectedTravel);
        return sample - travel;
    }

    static double computeTurretAngleDeg(double unwrapped, double zero, double direction, double ratio) {
        return direction * (unwrapped - zero) / ratio;
    }

    static double computeAimPower(double error, double velocity, double previousPower, double dt,
                                  double tolerance, double powerLimit, double slew, boolean inverted) {
        if (Math.abs(error) <= tolerance) return 0.0;

        // Positive error calls for clockwise motion. Damping must not drive away from the target.
        double requested = KP * error + KD * velocity;
        if (Math.signum(requested) != Math.signum(error)) {
            requested = 0.0;
        } else if (Math.abs(requested) > 1e-4) {
            requested += Math.copySign(KS, requested);
        }
        if (inverted) requested = -requested;
        requested = Math.max(-powerLimit, Math.min(powerLimit, requested));

        double maxChange = Math.max(0.01, slew * Math.max(dt, 0.001));
        double change = Math.max(-maxChange, Math.min(maxChange, requested - previousPower));
        // When changing aim modes, the new cap takes precedence over ramping down from the old cap.
        return Math.max(-powerLimit, Math.min(powerLimit, previousPower + change));
    }

    static double applySoftLimit(double power, double angle, double limit, boolean inverted) {
        double clockwisePower = inverted ? -power : power;
        if ((angle <= -limit && clockwisePower > 0.0) || (angle >= limit && clockwisePower < 0.0)) {
            return 0.0;
        }
        return power;
    }
}
