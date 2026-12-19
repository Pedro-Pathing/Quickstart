package org.firstinspires.ftc.teamcode;

import java.util.Collections;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import com.qualcomm.robotcore.hardware.HardwareMap;

import org.firstinspires.ftc.robotcore.external.Telemetry;

/** Coordinates turret aiming on the approach to and inside a shooting zone. */
public final class TurretTracker {
    private static final LimelightVision.AprilTagReading NO_READING =
            LimelightVision.AprilTagReading.empty(false, Collections.emptyList());

    private static final double COARSE_AIM_MAX_POWER = 0.45;
    private static final double COARSE_AIM_POWER_CHANGE_PER_SEC = 2.0;
    private static final double FINE_AIM_MAX_POWER = 0.18;
    private static final double RETURN_TO_ZERO_MAX_POWER = 0.30;
    private static final double FINE_AND_RETURN_POWER_CHANGE_PER_SEC = 1.25;
    private static final double COARSE_TOLERANCE_DEG = 4.0;
    private static final double MAX_VISION_CORRECTION_DEG = 25.0;
    private static final long MAX_VISION_FRAME_AGE_MS = 150;
    private static final long CHASSIS_SETTLE_MS = 250;
    private static final long STOPPED_PRE_AIM_TIMEOUT_MS = 1250;
    private static final long VISION_LOCK_SETTLE_MS = 100;
    private static final double REFERENCE_DISTANCE_IN = 72.0;
    private static final double RPM_PER_INCH = 2.5;
    private static final int MIN_RPM = 1400;
    private static final int MAX_RPM = 1650;

    private final LimelightVision limelightVision;
    private final TurretAngleController motor;
    private final Shooter shooter;
    private LimelightVision.AprilTagReading latestVisionReading = NO_READING;
    private long lastUpdateNs;
    private double pinpointHiveAngleRelRobotDeg = Double.NaN;
    private double pinpointDistanceInches = Double.NaN;
    private double targetTurretAngleDeg = Double.NaN;
    private double aimErrorDeg = Double.NaN;
    private boolean lockedOnTarget;
    private String trackingStatus = "INIT";

    private HiveFieldMap.Hive zoneHive;
    private boolean inShootingZone;
    private boolean approachingShootingZone;
    private AimMode activeMode = AimMode.OFF;
    private long zoneVisionStartedMs;
    private double chassisSpeed = Double.NaN;
    private double chassisTurnSpeed = Double.NaN;
    private long zoneStillSinceMs;
    private long turretStillSinceMs;
    private double stoppedPinpointTarget;
    private boolean stoppedPreAimDone;
    private double fineAimTarget = Double.NaN;
    private double manualTargetDeg = Double.NaN;  // held turret angle while auto aim is OFF
    private long lastZoneFrameMs;
    private long visionAlignedSinceMs;
    private HiveFieldMap.Hive recoveryHive;
    private final HiveResetCheck resetCheck = new HiveResetCheck();
    private long resetConfirmedUntilMs;

    public TurretTracker(Robot robot, double initialTurretAngle) {
        this(new LimelightVision(robot.limelight, robot.hardwareMap, Robot.LIMELIGHT_NAME),
                new TurretAngleController(robot.hardwareMap, robot.turret, initialTurretAngle), robot.shooter);
    }

    TurretTracker(HardwareMap hardwareMap) {
        this(new LimelightVision(hardwareMap),
                new TurretAngleController(hardwareMap, new Turret(hardwareMap)), null);
    }

    private TurretTracker(LimelightVision vision, TurretAngleController motor, Shooter shooter) {
        this.limelightVision = vision;
        this.motor = motor;
        this.shooter = shooter;
    }

    public void stop() {
        motor.cancelReturnToZero();
        motor.stop();
        endZoneAim();
        limelightVision.stop();
    }

    void resetForPoseChange() {
        stopHiveReset();
        inShootingZone = false;
        approachingShootingZone = false;
        endZoneAim();
        motor.stop();
    }

    public void zeroTurretEncoder() {
        motor.calibrateZero();
        endZoneAim();
    }

    public void requestReturnToZero() {
        if (!motor.requestReturnToZero()) {
            brakeZoneAim("NO ENCODER (CANNOT ZERO)");
        }
    }

    public void cancelReturnToZero() {
        motor.cancelReturnToZero();
    }

    /**
     * Moves the held turret angle by {@code deltaDeg} (+ = counterclockwise/left), starting from the
     * current angle. Only used while auto aim is OFF.
     */
    public void stepTurretTargetDeg(double deltaDeg) {
        if (!motor.hasAngle()) return;
        double base = Double.isFinite(manualTargetDeg) ? manualTargetDeg : motor.angle();
        double limit = TurretAngleController.SOFT_LIMIT_DEG;
        manualTargetDeg = Math.max(-limit, Math.min(limit, base + deltaDeg));
    }

    public void clearTurretTarget() {
        manualTargetDeg = Double.NaN;
    }

    public void adjustStaticOffsetDeg(double offset) {
        limelightVision.adjustStaticOffsetDeg(offset);
    }

    public void toggleInvertTurretDirection() {
        motor.toggleDirection();
        endZoneAim();
        motor.stop();
    }

    public String getTrackingStatus() {
        return trackingStatus;
    }

    /** Pinpoint distance (inches) to the hive currently being tracked, or NaN without a pose. */
    public double getPinpointDistanceInches() {
        return pinpointDistanceInches;
    }

    /** HIVE currently being tracked and its Limelight pipeline, e.g. "Red Hive 1 | pipeline 0". */
    public String getTrackedHiveStatus() {
        return zoneHive == null ? "NONE (no pose)" : zoneHive.label + " | pipeline " + zoneHive.pipeline;
    }

    public enum AimMode { OFF, PINPOINT_ONLY, PINPOINT_AND_LIMELIGHT }

    /** Driver inputs for the zone-gated TeleOp update. */
    public static final class Inputs {
        final boolean blueAlliance;
        final AimMode mode;
        final boolean autoFlywheel;
        final double manualPower;
        final HiveFieldMap.Hive fixedHive;  // null = closest alliance HIVE

        public Inputs(boolean blueAlliance, AimMode mode, boolean autoFlywheel, double manualPower) {
            this(blueAlliance, mode, autoFlywheel, manualPower, null);
        }

        /** Always aims at {@code fixedHive} instead of the closest alliance HIVE. */
        Inputs(boolean blueAlliance, AimMode mode, boolean autoFlywheel, double manualPower,
               HiveFieldMap.Hive fixedHive) {
            this.blueAlliance = blueAlliance;
            this.mode = mode;
            this.autoFlywheel = autoFlywheel;
            this.manualPower = manualPower;
            this.fixedHive = fixedHive;
        }
    }

    /** Updates zone-gated aim using the chassis pose and velocity from the same Pedro update. */
    public void update(Pose pose, Velocity velocity, Inputs inputs) {
        long nowNs = System.nanoTime();
        double elapsedSec = lastUpdateNs == 0 ? 0.02 : (nowNs - lastUpdateNs) / 1e9;
        lastUpdateNs = nowNs;
        motor.update(elapsedSec);
        double controlDt = Math.min(0.04, elapsedSec);
        long nowMs = System.currentTimeMillis();

        boolean hasPose = PinpointHiveTracker.hasFieldPose(pose);
        inShootingZone = hasPose && HiveFieldMap.inShootingZone(pose, inShootingZone);
        HiveFieldMap.Hive approachHive = hasPose && !inShootingZone
                ? HiveFieldMap.approachedHive(pose, velocity, inputs.blueAlliance) : null;
        approachingShootingZone = approachHive != null;
        HiveFieldMap.Hive selectedHive = inputs.fixedHive != null ? inputs.fixedHive : approachHive;
        if (hasPose && selectedHive == null) {
            selectedHive = HiveFieldMap.select(inputs.blueAlliance, pose.x(), pose.y());
        }
        if (inputs.mode != AimMode.OFF || selectedHive != zoneHive || !inShootingZone) {
            stopHiveReset();
        }
        if (selectedHive != zoneHive) {
            endZoneAim();
            zoneHive = selectedHive;
        }
        pinpointHiveAngleRelRobotDeg = hasPose ? PinpointHiveTracker.bearingDeg(pose, zoneHive) : Double.NaN;
        pinpointDistanceInches = hasPose ? PinpointHiveTracker.distanceInches(pose, zoneHive) : Double.NaN;
        chassisSpeed = velocity == null ? Double.NaN : velocity.linSpeed();
        chassisTurnSpeed = velocity == null ? Double.NaN : Math.abs(Math.toDegrees(velocity.omega));

        if (!motor.hasAngle() || !motor.isCalibrated()) stopHiveReset();
        if (!motor.hasAngle()) {
            motor.cancelReturnToZero();
            endZoneAim();
            brakeZoneAim("CHECK TURRET ENCODER");
        } else if (Math.abs(inputs.manualPower) > 1e-3) {
            endZoneAim();
            motor.jog(inputs.manualPower);
            trackingStatus = "MANUAL OVERRIDE";
        } else if (!motor.isCalibrated()) {
            motor.cancelReturnToZero();
            endZoneAim();
            brakeZoneAim("CALIBRATE TURRET ZERO");
        } else if (motor.isReturningToZero()) {
            endZoneAim();
            targetTurretAngleDeg = 0.0;
            motor.returnToZero(RETURN_TO_ZERO_MAX_POWER, FINE_AND_RETURN_POWER_CHANGE_PER_SEC, controlDt);
            trackingStatus = motor.isReturningToZero() ? "RETURNING TO ZERO" : "ZEROED";
        } else if (inputs.mode == AimMode.OFF && Double.isFinite(manualTargetDeg)) {
            endZoneAim();
            aimAtZoneTarget(manualTargetDeg, 1.0, COARSE_AIM_MAX_POWER, COARSE_AIM_POWER_CHANGE_PER_SEC, controlDt);
            trackingStatus = String.format(java.util.Locale.US, "MANUAL %.0f°", manualTargetDeg);
        } else {
            updateAutomaticZoneAim(inputs.mode, hasPose, nowMs, controlDt);
        }

        double distance = lockedOnTarget && latestVisionReading.distanceInches > 1.0
                ? latestVisionReading.distanceInches : pinpointDistanceInches;
        int targetRpm = inShootingZone && distance > 1.0
                ? computeDistanceAdjustedRpm(distance)
                : Shooter.TELEOP_RPM;
        if (shooter != null && inputs.autoFlywheel && shooter.getCurrentRPM() != targetRpm) {
            shooter.setRPM(targetRpm);
        }
    }

    // RobotTeleop calls this only after an OFF update. Never queue a press for a later frame.
    String updateHiveReset(boolean pressed) {
        if (activeMode != AimMode.OFF || !inShootingZone || zoneHive == null) return "Need pose + shooting zone";
        if (!motor.hasAngle() || !motor.isCalibrated()) return "Check encoder / zero";
        long now = System.currentTimeMillis();
        if (recoveryHive == null) {
            recoveryHive = zoneHive;
            limelightVision.start(zoneHive.pipeline);
        }
        boolean still = !motor.isReturningToZero() && motor.power() == 0.0
                && chassisSpeed <= 1.0 && chassisTurnSpeed <= 3.0 && Math.abs(motor.velocity()) <= 5.0;
        if (!resetCheck.settled(still, now)) {
            resetConfirmedUntilMs = 0;
            return "Hold robot and turret still";
        }
        if (now < resetConfirmedUntilMs) return "SYNCED | G2 X resumes aim";

        LimelightVision.AprilTagReading reading = limelightVision.update(
                motor.angle(), zoneHive, resetCheck.stillSinceMs, MAX_VISION_FRAME_AGE_MS);
        double error = LimelightVision.computeTurretTurnAngleDeg(
                reading.rawBearingDeg, limelightVision.getStaticOffsetDeg());
        double candidate = reading.targetVisible
                ? motor.recoveryCandidate(pinpointHiveAngleRelRobotDeg, error) : Double.NaN;
        boolean ready = resetCheck.confirm(candidate, limelightVision.getValidatedCaptureTimeMs());
        if (!reading.targetVisible) return "Aim at HIVE | no fresh tag";
        if (!Double.isFinite(candidate)) return "Check alignment / pose / zero";
        if (!ready) return "Checking tag";
        if (!pressed) return "READY | press Y";

        clearTurretTarget();
        motor.restoreEncoderTurn(candidate);
        targetTurretAngleDeg = Double.NaN;
        resetConfirmedUntilMs = now + 3000;
        return "SYNCED | G2 X resumes aim";
    }

    private void stopHiveReset() {
        if (recoveryHive == null) return;
        limelightVision.pause();
        recoveryHive = null;
        resetCheck.reset();
        resetConfirmedUntilMs = 0;
    }

    private void updateAutomaticZoneAim(AimMode requestedMode, boolean hasPose, long nowMs, double dt) {
        String holdReason = null;
        if (requestedMode == AimMode.OFF) holdReason = "AUTO AIM OFF";
        else if (!hasPose) holdReason = "NO PINPOINT POSE";
        else if (!inShootingZone && !approachingShootingZone) holdReason = "OUTSIDE SHOOTING ZONE";
        else if (Math.abs(pinpointHiveAngleRelRobotDeg) > TurretAngleController.SOFT_LIMIT_DEG
                || motor.atHardLimit()) {
            holdReason = "TURN CHASSIS TOWARD HIVE";
        }
        if (holdReason != null) {
            endZoneAim();
            brakeZoneAim(holdReason);
            return;
        }

        AimMode mode = inShootingZone ? requestedMode : AimMode.PINPOINT_ONLY;
        if (mode != activeMode) {
            boolean wasAiming = activeMode != AimMode.OFF;
            endZoneAim();
            activeMode = mode;
            if (mode == AimMode.PINPOINT_AND_LIMELIGHT) {
                limelightVision.start(zoneHive.pipeline);
                zoneVisionStartedMs = nowMs;
            }
            if (!wasAiming) motor.stop();
        }
        if (mode == AimMode.PINPOINT_AND_LIMELIGHT) {
            latestVisionReading = limelightVision.update(
                    motor.angle(), zoneHive, zoneVisionStartedMs, MAX_VISION_FRAME_AGE_MS);
        }

        boolean nearStop = zoneStillSinceMs == 0
                ? chassisSpeed <= 3.0 && chassisTurnSpeed <= 8.0
                : chassisSpeed <= 5.0 && chassisTurnSpeed <= 12.0;
        if (!inShootingZone || !nearStop) {
            resetZoneAcquisition();
            aimAtZoneTarget(pinpointHiveAngleRelRobotDeg, COARSE_TOLERANCE_DEG,
                    COARSE_AIM_MAX_POWER, COARSE_AIM_POWER_CHANGE_PER_SEC, dt);
            trackingStatus = inShootingZone ? "PINPOINT PRE-AIM" : "PINPOINT APPROACH AIM";
            return;
        }

        updateStoppedAim(nowMs, dt);
    }

    private void updateStoppedAim(long nowMs, double dt) {
        if (zoneStillSinceMs == 0) {
            zoneStillSinceMs = nowMs;
            stoppedPinpointTarget = pinpointHiveAngleRelRobotDeg;
        }
        if (activeMode == AimMode.PINPOINT_AND_LIMELIGHT && updateFineAim(nowMs, dt)) {
            return;
        }

        boolean coarseAligned = Math.abs(motor.angle() - stoppedPinpointTarget) <= COARSE_TOLERANCE_DEG;
        stoppedPreAimDone |= coarseAligned || nowMs - zoneStillSinceMs >= STOPPED_PRE_AIM_TIMEOUT_MS;
        if (stoppedPreAimDone) {
            if (activeMode == AimMode.PINPOINT_ONLY) {
                brakeZoneAim(coarseAligned ? "PINPOINT ON TARGET" : "HOLD: PINPOINT AIM INCOMPLETE");
            } else {
                brakeZoneAim("HOLD: WAITING FOR HIVE TAG");
            }
        } else {
            aimAtZoneTarget(stoppedPinpointTarget, COARSE_TOLERANCE_DEG,
                    COARSE_AIM_MAX_POWER, COARSE_AIM_POWER_CHANGE_PER_SEC, dt);
            trackingStatus = "FINISHING PINPOINT AIM";
        }
    }

    private boolean updateFineAim(long nowMs, double dt) {
        if (Math.abs(motor.velocity()) > 10.0) {
            turretStillSinceMs = 0;
        } else if (turretStillSinceMs == 0) {
            turretStillSinceMs = nowMs;
        }
        long frameMs = limelightVision.getValidatedCaptureTimeMs();
        boolean chassisSettled = nowMs - zoneStillSinceMs >= CHASSIS_SETTLE_MS;
        boolean settledFrame = chassisSettled && turretStillSinceMs > 0
                && frameMs >= Math.max(zoneStillSinceMs, turretStillSinceMs);
        // A settled raw optical sample avoids the lag of filtering errors from a rotating camera.
        // Smooth the resulting target angle, which is in the chassis frame.
        double opticalError = LimelightVision.computeTurretTurnAngleDeg(
                latestVisionReading.rawBearingDeg, limelightVision.getStaticOffsetDeg());
        if (latestVisionReading.targetVisible && settledFrame && frameMs != lastZoneFrameMs) {
            lastZoneFrameMs = frameMs;
            double measuredTarget = motor.angle() - opticalError;
            if (Math.abs(measuredTarget) <= TurretAngleController.SOFT_LIMIT_DEG
                    && Math.abs(measuredTarget - stoppedPinpointTarget) <= MAX_VISION_CORRECTION_DEG) {
                fineAimTarget = Double.isFinite(fineAimTarget)
                        ? 0.5 * (fineAimTarget + measuredTarget) : measuredTarget;
            } else {
                fineAimTarget = Double.NaN;
                stoppedPreAimDone = true;
            }
        }

        if (!latestVisionReading.targetVisible && Double.isFinite(fineAimTarget)) {
            // Brake at the current orientation. Resume only from a newly settled observation.
            fineAimTarget = Double.NaN;
            brakeZoneAim("HOLD: NO FRESH HIVE TAG");
            return true;
        }
        if (Double.isFinite(fineAimTarget)) {
            stoppedPreAimDone = true;
            double tolerance = lockedOnTarget ? 1.5 : 1.0;
            aimAtZoneTarget(fineAimTarget, tolerance,
                    FINE_AIM_MAX_POWER, FINE_AND_RETURN_POWER_CHANGE_PER_SEC, dt);
            if (settledFrame && Math.abs(aimErrorDeg) <= tolerance && Math.abs(opticalError) <= tolerance) {
                if (visionAlignedSinceMs == 0) visionAlignedSinceMs = frameMs;
                lockedOnTarget = frameMs - visionAlignedSinceMs >= VISION_LOCK_SETTLE_MS;
            } else {
                lockedOnTarget = false;
                visionAlignedSinceMs = 0;
            }
            trackingStatus = lockedOnTarget ? "AIM LOCKED" : "LIMELIGHT FINE AIM";
            return true;
        }

        return false;
    }

    private void aimAtZoneTarget(double target, double tolerance, double powerLimit, double slew, double dt) {
        targetTurretAngleDeg = target;
        aimErrorDeg = motor.angle() - target;
        motor.aim(aimErrorDeg, tolerance, powerLimit, slew, dt, 0.0);
    }

    private void brakeZoneAim(String reason) {
        lockedOnTarget = false;
        visionAlignedSinceMs = 0;
        aimErrorDeg = Double.NaN;
        motor.stop();
        trackingStatus = reason;
    }

    private void endZoneAim() {
        if (activeMode == AimMode.PINPOINT_AND_LIMELIGHT) {
            limelightVision.pause();
            latestVisionReading = NO_READING;
        }
        activeMode = AimMode.OFF;
        resetZoneAcquisition();
    }

    private void resetZoneAcquisition() {
        zoneStillSinceMs = 0;
        turretStillSinceMs = 0;
        stoppedPreAimDone = false;
        fineAimTarget = Double.NaN;
        lockedOnTarget = false;
        visionAlignedSinceMs = 0;
        lastZoneFrameMs = 0;
    }

    public void addZoneTelemetry(Telemetry telemetry) {
        String zoneStatus = inShootingZone ? "IN ZONE" : approachingShootingZone ? "APPROACHING" : "OUTSIDE";
        telemetry.addData("Zone", "%s | %.1f in/s | %.1f deg/s", zoneStatus, chassisSpeed, chassisTurnSpeed);
        telemetry.addData("Aim", "Pinpoint %.1f° at %.1f in | turret %.1f° to %.1f° | power %.2f",
                pinpointHiveAngleRelRobotDeg, pinpointDistanceInches,
                motor.angle(), targetTurretAngleDeg, motor.power());
        if (zoneHive != null) {
            telemetry.addData("HIVE", "%s | pipeline %d", zoneHive.label, zoneHive.pipeline);
        }
        if (activeMode == AimMode.PINPOINT_AND_LIMELIGHT) {
            limelightVision.addTelemetry(telemetry);
        }
    }

    static int computeDistanceAdjustedRpm(double distanceIn) {
        double rpm = Shooter.TELEOP_RPM + (distanceIn - REFERENCE_DISTANCE_IN) * RPM_PER_INCH;
        return (int) Math.round(Math.max(MIN_RPM, Math.min(MAX_RPM, rpm)));
    }
}
