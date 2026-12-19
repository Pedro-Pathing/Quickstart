package org.firstinspires.ftc.teamcode;

import java.util.Collections;

import com.pedropathing.math.Pose;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Continuous tracking for the turret, distance calibration, and integration diagnostic modes. */
final class DiagnosticTurretTracker {
    private static final double LOCK_TOLERANCE_DEG = 3.0;
    private static final double UNLOCK_TOLERANCE_DEG = 4.5;
    private static final double POWER_CHANGE_PER_SEC = 18.0;
    private static final long VISION_GRACE_MS = 150;

    private enum Source {
        VISION, BLENDED, PINPOINT, LAST_FRAME, NONE
    }

    private final LimelightVision vision;
    private final TurretAngleController motor;
    private LimelightVision.AprilTagReading frame =
            LimelightVision.AprilTagReading.empty(false, Collections.emptyList());
    private boolean blueAlliance;
    private boolean highFieldHalf;
    private HiveFieldMap.Hive hive;
    private long lastUpdateNs;
    private long lastVisibleMs;
    private double previousHeading = Double.NaN;
    private double headingVelocity;
    private double pinpointBearing = Double.NaN;
    private double pinpointDistance = Double.NaN;
    private double pinpointOffset;
    private boolean calibratedBias;
    private double lastFrameTarget = Double.NaN;
    private double error;
    private boolean locked;
    private Source source = Source.NONE;
    private String status = "INIT";

    DiagnosticTurretTracker(Robot robot) {
        vision = new LimelightVision(robot.limelight, robot.hardwareMap, Robot.LIMELIGHT_NAME);
        motor = new TurretAngleController(robot.hardwareMap, robot.turret);
        setAlliance(Robot.currentAlliance);
    }

    void start() {
        lastUpdateNs = System.nanoTime();
        vision.start();
    }

    void stop() {
        motor.cancelReturnToZero();
        motor.stop();
        vision.stop();
    }

    void setAlliance(String alliance) {
        blueAlliance = "BLUE".equalsIgnoreCase(alliance);
        highFieldHalf = blueAlliance;
        selectHive();
    }

    void flipFieldHalf() {
        highFieldHalf = !highFieldHalf;
        selectHive();
    }

    private void selectHive() {
        hive = HiveFieldMap.forFieldHalf(blueAlliance, highFieldHalf);
        pinpointOffset = 0.0;
        calibratedBias = false;
        vision.configureTarget(hive.pipeline, LimelightVision.ANY_TAG_ID);
        motor.stop();
        resetTracking();
    }

    private void resetTracking() {
        lastFrameTarget = Double.NaN;
        lastVisibleMs = 0;
        previousHeading = Double.NaN;
        headingVelocity = 0.0;
        source = Source.NONE;
        error = Double.NaN;
        locked = false;
        vision.resetFilter();
    }

    void standby() {
        motor.cancelReturnToZero();
        motor.stop();
        resetTracking();
    }

    void requestReturnToZero() {
        if (!motor.requestReturnToZero()) status = "NO ENCODER (CANNOT ZERO)";
    }

    void zeroTurretEncoder() {
        motor.calibrateZero();
        resetTracking();
    }

    void adjustStaticOffsetDeg(double offset) { vision.adjustStaticOffsetDeg(offset); }
    double getStaticOffsetDeg() { return vision.getStaticOffsetDeg(); }
    boolean isInvertTurretDirection() { return motor.isInverted(); }

    void toggleInvertTurretDirection() {
        motor.toggleDirection();
        motor.stop();
        resetTracking();
    }

    boolean isTargetVisible() { return frame.targetVisible; }
    double getDistanceInches() { return frame.distanceInches; }
    int getLockedTagId() { return frame.tagId; }

    void update(boolean autoAim, double manualPower, Pose pose) {
        long now = System.nanoTime();
        double dt = lastUpdateNs == 0 ? 0.02 : Math.max(0.001, (now - lastUpdateNs) / 1e9);
        lastUpdateNs = now;
        long nowMs = System.currentTimeMillis();
        motor.update(dt);
        updatePinpoint(pose, dt);
        frame = vision.update(motor.angle());

        Source previousSource = source;
        source = selectAim(nowMs);
        if (source != previousSource && (source == Source.NONE || source == Source.PINPOINT)) {
            motor.stop();
            locked = false;
        }

        if (Math.abs(manualPower) > 1e-3) {
            resetTracking();
            motor.jog(manualPower);
            status = "MANUAL OVERRIDE";
        } else if (motor.atHardLimit()) {
            motor.stop();
            status = "HARD LIMIT CUTOFF";
        } else if (motor.isReturningToZero()) {
            boolean hasAngle = motor.hasAngle();
            motor.returnToZero(TurretAngleController.MAX_POWER, POWER_CHANGE_PER_SEC, dt);
            status = !hasAngle ? "NO ENCODER (CANNOT ZERO)"
                    : motor.isReturningToZero() ? "RETURNING TO ZERO" : "ZEROED";
        } else if (!autoAim || source == Source.NONE || !Double.isFinite(error)) {
            motor.stop();
            if (!autoAim) {
                status = "STANDBY";
            } else if (lastVisibleMs > 0 && nowMs - lastVisibleMs < VISION_GRACE_MS) {
                status = "VISION HOLD";
            } else {
                status = vision.isConnected() ? "NO TAG" : "LIMELIGHT DISCONNECTED";
            }
        } else {
            double tolerance = locked ? UNLOCK_TOLERANCE_DEG : LOCK_TOLERANCE_DEG;
            locked = Math.abs(error) <= tolerance;
            double feedforward = Math.abs(headingVelocity) >= 5.0
                    ? headingFeedforward(headingVelocity, motor.isInverted()) : 0.0;
            motor.aim(error, locked ? UNLOCK_TOLERANCE_DEG : LOCK_TOLERANCE_DEG,
                    TurretAngleController.MAX_POWER, POWER_CHANGE_PER_SEC, dt, feedforward);
            status = locked ? "AIM LOCKED" : "TRACKING";
        }
    }

    private void updatePinpoint(Pose pose, double dt) {
        if (!PinpointHiveTracker.hasPose(pose)) {
            previousHeading = Double.NaN;
            headingVelocity = 0.0;
            pinpointBearing = Double.NaN;
            pinpointDistance = Double.NaN;
            return;
        }
        double heading = Math.toDegrees(pose.heading());
        if (Double.isFinite(previousHeading)) {
            double delta = LimelightVision.normalizeAngleDeg(heading - previousHeading);
            headingVelocity = 0.25 * delta / dt + 0.75 * headingVelocity;
        }
        previousHeading = heading;
        pinpointBearing = PinpointHiveTracker.bearingDeg(pose, hive);
        pinpointDistance = PinpointHiveTracker.distanceInches(pose, hive);
    }

    private Source selectAim(long nowMs) {
        if (frame.targetVisible) {
            lastVisibleMs = nowMs;
            if (Double.isFinite(frame.hiveAngleRelRobotDeg)) {
                lastFrameTarget = recoveryAngle(frame.hiveAngleRelRobotDeg, frame.turretTurnAngleDeg);
                if (Double.isFinite(pinpointBearing)) {
                    error = motor.angle() - clampTarget(blendPinpointAndVision(frame.hiveAngleRelRobotDeg));
                    return Source.BLENDED;
                }
            }
            error = frame.turretTurnAngleDeg;
            return Source.VISION;
        }
        if (motor.hasAngle() && Double.isFinite(pinpointBearing)) {
            error = motor.angle() - clampTarget(LimelightVision.normalizeAngleDeg(pinpointBearing + pinpointOffset));
            return Source.PINPOINT;
        }
        if (motor.hasAngle() && Double.isFinite(lastFrameTarget)) {
            error = motor.angle() - lastFrameTarget;
            return Source.LAST_FRAME;
        }
        error = Double.NaN;
        return Source.NONE;
    }

    private double blendPinpointAndVision(double visionBearing) {
        if (Math.abs(headingVelocity) <= 15.0 && Math.abs(motor.velocity()) <= 25.0) {
            double difference = LimelightVision.normalizeAngleDeg(visionBearing - pinpointBearing);
            pinpointOffset = calibratedBias ? blendAngles(difference, pinpointOffset, 0.10) : difference;
            calibratedBias = true;
        }
        if (!calibratedBias) return visionBearing;
        double corrected = LimelightVision.normalizeAngleDeg(pinpointBearing + pinpointOffset);
        return blendAngles(visionBearing, corrected, 0.50);
    }

    static double blendAngles(double angle, double reference, double weight) {
        double difference = LimelightVision.normalizeAngleDeg(angle - reference);
        return LimelightVision.normalizeAngleDeg(reference + weight * difference);
    }

    static double headingFeedforward(double headingVelocity, boolean inverted) {
        double power = 0.0008 * headingVelocity;
        if (inverted) power = -power;
        return Math.max(-0.35, Math.min(0.35, power));
    }

    static double recoveryAngle(double lastBearing, double turnError) {
        double lead = Math.abs(turnError) >= 8.0 ? -Math.copySign(12.0, turnError) : 0.0;
        return clampTarget(clampTarget(lastBearing) + lead);
    }

    private static double clampTarget(double target) {
        double limit = TurretAngleController.SOFT_LIMIT_DEG;
        return Math.max(-limit, Math.min(limit, target));
    }

    void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Turret", "%s | %s | %s", status, hive.label, source);
        telemetry.addData("Pinpoint", "bearing=%.1f° | distance=%.1f in | offset=%+.1f°",
                pinpointBearing, pinpointDistance, pinpointOffset);
        telemetry.addData("Aim", "error=%.1f° | power=%.3f", error, motor.power());
        motor.addTelemetry(telemetry);
        vision.addTelemetry(telemetry);
    }
}
