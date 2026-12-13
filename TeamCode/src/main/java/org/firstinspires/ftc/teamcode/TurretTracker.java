package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.qualcomm.hardware.limelightvision.Limelight3A;
import com.qualcomm.robotcore.hardware.AnalogInput;
import com.qualcomm.robotcore.hardware.HardwareMap;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.List;
import java.util.Locale;

/**
 * AprilTag-relative Limelight 3A turret tracker with integrated MelonBotics absolute encoder
 * and automatic field-half pipeline switching.
 *
 * <p>Core behavior:
 * <ul>
 *   <li><b>AprilTag-relative tracking</b>: Reads Limelight {@code FiducialResult} 3D poses
 *       ({@code targetPoseCameraSpace} and {@code cameraPoseTargetSpace}) to compute the exact
 *       horizontal bearing and planar distance to the visible AprilTag, then drives the turret
 *       to center the tag.</li>
 *   <li><b>MelonBotics absolute encoder</b>: Reads the analog encoder ({@code "turretEncoder"},
 *       2.75:1 gear ratio), unwraps across 0/360°, enforces ±170° soft limits, supports
 *       calibrating zero ({@link #zeroTurretEncoder()}), and actively drives the turret back to
 *       0° straight ahead ({@link #requestReturnToZero()}).</li>
 *   <li><b>Field-half pipeline switching</b>: Uses the robot's field X position across the 144"
 *       field midline (72" with hysteresis) to automatically switch the Limelight between the
 *       Red-side and Blue-side AprilTag pipelines as the active hive changes during the match.</li>
 * </ul>
 * </p>
 */
public class TurretTracker {

    public enum FieldHalf {
        RED_SIDE,
        BLUE_SIDE
    }

    public enum TrackingSource {
        LIMELIGHT_AND_PINPOINT,
        LIMELIGHT_ONLY,
        PINPOINT_FALLBACK,
        NONE
    }

    public static final String DEFAULT_LIMELIGHT_NAME = "limelight";
    public static final String DEFAULT_ENCODER_NAME = "turretEncoder";
    public static final double METERS_TO_INCHES = 39.37007874;

    // Measured Hive field coordinates (inches, 144x144 field; from Kushal's Pinpoint calibration)
    public static final double DEFAULT_RED_GOAL_X = 57.0;
    public static final double DEFAULT_RED_GOAL_Y = 118.0;
    public static final double DEFAULT_BLUE_GOAL_X = 84.0;
    public static final double DEFAULT_BLUE_GOAL_Y = 51.0;

    // Pinpoint + Limelight fusion defaults
    public static final double DEFAULT_HEADING_FF = 0.0012;        // power per deg/sec of chassis rotation
    public static final double DEFAULT_PINPOINT_OFFSET_ALPHA = 0.20;
    // Limelight frames are stale by the time they are processed. While the chassis rotates faster
    // than this, aim with Pinpoint (zero latency, corrected by the learned offset) instead of vision,
    // and don't learn the offset from the stale frames.
    public static final double DEFAULT_FAST_TURN_DEG_PER_SEC = 40.0;
    // Low-pass on the chassis angular velocity (1.0 = no filtering)
    public static final double DEFAULT_HEADING_VEL_FILTER_ALPHA = 0.4;
    public static final double DEFAULT_MAX_PINPOINT_OFFSET_DEG = 25.0;

    // MelonBotics absolute encoder defaults (encoder gear : turret gear = 1 : 2.75)
    public static final double DEFAULT_ENCODER_PER_TURRET = 2.75;
    public static final double DEFAULT_ENCODER_DIRECTION = 1.0;
    public static final double DEFAULT_TURRET_LIMIT_DEG = 170.0;
    public static final double DEFAULT_RETURN_TO_ZERO_DEADBAND_DEG = 1.5;

    // Field-half pipeline switching defaults (144x144 FTC field, midline at X = 72 in)
    public static final double FIELD_MIDLINE_X_IN = Robot.FIELD_MIDLINE_X_IN;
    public static final double DEFAULT_FIELD_HALF_HYSTERESIS_IN = 3.0;

    // Turret PD & shaping defaults
    public static final double DEFAULT_KP = 0.025;
    public static final double DEFAULT_KD = 0.004;
    public static final double DEFAULT_DEADBAND_DEG = 1.0;
    public static final double DEFAULT_MIN_POWER = 0.08;
    public static final double DEFAULT_MAX_POWER = 0.55;
    public static final double DEFAULT_MAX_ACCEL_PER_SEC = 4.0;
    public static final double DEFAULT_BEARING_FILTER_ALPHA = 0.65;
    public static final double DEFAULT_STATIC_OFFSET_DEG = 0.0;

    // Gentle distance-based flywheel RPM defaults
    public static final int DEFAULT_BASE_RPM = Shooter.TELEOP_RPM;
    public static final double DEFAULT_REFERENCE_DISTANCE_IN = 72.0;
    public static final double DEFAULT_RPM_PER_INCH = 2.5;
    public static final int DEFAULT_MIN_RPM = 1400;
    public static final int DEFAULT_MAX_RPM = 1650;

    private final LimelightVision limelightVision;
    private AnalogInput turretEncoder;
    private final Turret turret;
    private final Shooter shooter;

    // Field-half & pipeline configuration
    private int redSidePipelineIndex = Robot.PIPELINE_ID_RED;
    private int blueSidePipelineIndex = Robot.PIPELINE_ID_BLUE;
    private int redSideTagId = Robot.RED_TARGET_TAG_ID;
    private int blueSideTagId = Robot.BLUE_TARGET_TAG_ID;
    private FieldHalf activeFieldHalf = FieldHalf.RED_SIDE;
    private boolean autoFieldHalfSwitchEnabled = false;
    private double fieldMidlineXIn = FIELD_MIDLINE_X_IN;
    private double fieldHalfHysteresisIn = DEFAULT_FIELD_HALF_HYSTERESIS_IN;
    private double lastRobotXInches = Double.NaN;
    private double lastRobotYInches = Double.NaN;
    private double lastRobotHeadingDeg = Double.NaN;
    private double prevRobotHeadingDeg = Double.NaN;
    private double chassisHeadingVelDegPerSec = 0.0;

    // Target Hive field coordinates for Pinpoint tracking
    private double redGoalX = DEFAULT_RED_GOAL_X;
    private double redGoalY = DEFAULT_RED_GOAL_Y;
    private double blueGoalX = DEFAULT_BLUE_GOAL_X;
    private double blueGoalY = DEFAULT_BLUE_GOAL_Y;
    private double targetGoalX = DEFAULT_RED_GOAL_X;
    private double targetGoalY = DEFAULT_RED_GOAL_Y;
    private boolean pinpointFallbackEnabled = true;
    private double kHeadingFF = DEFAULT_HEADING_FF;
    private double pinpointAngleOffsetDeg = 0.0;
    private double pinpointHiveAngleRelRobotDeg = Double.NaN;
    private double pinpointDistanceInches = Double.NaN;
    private double visionPinpointDiffDeg = Double.NaN;
    private TrackingSource activeTrackingSource = TrackingSource.NONE;

    private String alliance = Robot.currentAlliance;

    // MelonBotics absolute encoder state
    private boolean encoderConnected = false;
    private double encoderPerTurret = DEFAULT_ENCODER_PER_TURRET;
    private double encoderDirection = DEFAULT_ENCODER_DIRECTION;
    private double turretLimitDeg = DEFAULT_TURRET_LIMIT_DEG;
    private double rawEncoderDeg = 0.0;
    private double rawEncoderVoltage = 0.0;
    private double lastEncoderDeg = 0.0;
    private double unwrappedEncoderDeg = 0.0;
    private double zeroEncoderDeg = 0.0;
    private double turretAngleDeg = 0.0;
    private double targetTurretAngleDeg = 0.0;
    private boolean returningToZero = false;
    private double returnToZeroDeadbandDeg = DEFAULT_RETURN_TO_ZERO_DEADBAND_DEG;

    // Live-tunable aiming parameters
    private double kP = DEFAULT_KP;
    private double kD = DEFAULT_KD;
    private double deadbandDeg = DEFAULT_DEADBAND_DEG;
    private double minPower = DEFAULT_MIN_POWER;
    private double maxPower = DEFAULT_MAX_POWER;
    private double maxAccelPerSec = DEFAULT_MAX_ACCEL_PER_SEC;
    private boolean invertTurretDirection = false;

    // Distance-based flywheel RPM parameters
    private int baseRpm = DEFAULT_BASE_RPM;
    private double referenceDistanceIn = DEFAULT_REFERENCE_DISTANCE_IN;
    private double rpmPerInch = DEFAULT_RPM_PER_INCH;
    private int minRpm = DEFAULT_MIN_RPM;
    private int maxRpm = DEFAULT_MAX_RPM;

    // Latest AprilTag-relative vision state (populated from LimelightVision)
    private LimelightVision.AprilTagReading latestVisionReading =
            LimelightVision.AprilTagReading.empty(false, java.util.Collections.emptyList());
    private double aimErrorDeg = 0.0;
    private double hiveAngleRelRobotDeg = Double.NaN;

    private double commandedTurretPower = 0.0;
    private double lastControlErrorDeg = 0.0;
    private int computedTargetRpm = DEFAULT_BASE_RPM;
    private boolean lockedOnTarget = false;
    private long lastUpdateNs = 0L;

    private String trackingStatus = "INIT";

    public TurretTracker(HardwareMap hardwareMap, Turret turret, Shooter shooter) {
        this(null, null, hardwareMap, turret, shooter);
    }

    public TurretTracker(Robot robot) {
        this(robot != null ? robot.limelight : null,
             null,
             robot != null ? robot.hardwareMap : null,
             robot != null ? robot.turret : null,
             robot != null ? robot.shooter : null);
    }

    private TurretTracker(Limelight3A existingLimelight,
                          AnalogInput existingEncoder,
                          HardwareMap hardwareMap,
                          Turret turret,
                          Shooter shooter) {
        this.turret = turret;
        this.shooter = shooter;
        this.limelightVision = new LimelightVision(existingLimelight, hardwareMap, DEFAULT_LIMELIGHT_NAME);

        if (existingEncoder != null) {
            attachEncoder(existingEncoder);
        } else if (hardwareMap != null) {
            try {
                AnalogInput enc = hardwareMap.get(AnalogInput.class, DEFAULT_ENCODER_NAME);
                attachEncoder(enc);
            } catch (Exception e) {
                this.turretEncoder = null;
                this.encoderConnected = false;
            }
        }

        setAlliance(Robot.currentAlliance);
    }

    private void attachEncoder(AnalogInput encoder) {
        this.turretEncoder = encoder;
        this.encoderConnected = (encoder != null);
        if (this.encoderConnected) {
            double deg = readRawEncoderDegrees();
            this.rawEncoderDeg = deg;
            this.lastEncoderDeg = deg;
            this.unwrappedEncoderDeg = deg;
            // Reference 0° to the calibrated center encoder angle (Turret.getCenterEncoderDegrees())
            this.zeroEncoderDeg = deg - unwrapEncoderDeltaDeg(deg, Turret.getCenterEncoderDegrees());
            this.turretAngleDeg = computeTurretAngleDeg(
                    unwrappedEncoderDeg, zeroEncoderDeg, encoderDirection, encoderPerTurret);
            this.targetTurretAngleDeg = this.turretAngleDeg;
        }
    }

    /**
     * Starts Limelight polling and switches to the configured pipeline.
     */
    public void start() {
        lastUpdateNs = System.nanoTime();
        limelightVision.start();
    }

    /**
     * Stops Limelight polling and halts the turret.
     */
    public void stop() {
        returningToZero = false;
        if (turret != null) {
            turret.stop();
        }
        commandedTurretPower = 0.0;
        limelightVision.stop();
    }

    // ── MelonBotics Absolute Encoder & Return-to-Zero Controls ────

    /**
     * Calibrates the MelonBotics absolute encoder so the turret's current physical direction
     * becomes 0.0° (straight forward).
     */
    public void zeroTurretEncoder() {
        if (encoderConnected) {
            updateEncoder();
            zeroEncoderDeg = unwrappedEncoderDeg;
        }
        turretAngleDeg = 0.0;
        targetTurretAngleDeg = 0.0;
        returningToZero = false;
    }

    /**
     * Commands the turret to actively drive back to 0.0° (straight forward) using the
     * MelonBotics absolute encoder. Cancels automatically once centered or on manual override.
     */
    public void requestReturnToZero() {
        if (!encoderConnected) {
            returningToZero = false;
            trackingStatus = "NO ENCODER (CANNOT ZERO)";
            return;
        }
        returningToZero = true;
        targetTurretAngleDeg = 0.0;
        lastControlErrorDeg = turretAngleDeg;
        lockedOnTarget = false;
    }

    /**
     * Cancels an active return-to-zero movement.
     */
    public void cancelReturnToZero() {
        returningToZero = false;
    }

    public boolean isReturningToZero() {
        return returningToZero;
    }

    private void updateEncoder() {
        if (!encoderConnected || turretEncoder == null) {
            return;
        }
        double currentDeg = readRawEncoderDegrees();
        double delta = unwrapEncoderDeltaDeg(currentDeg, lastEncoderDeg);
        unwrappedEncoderDeg += delta;
        lastEncoderDeg = currentDeg;
        rawEncoderDeg = currentDeg;
        turretAngleDeg = computeTurretAngleDeg(
                unwrappedEncoderDeg, zeroEncoderDeg, encoderDirection, encoderPerTurret);
    }

    private double readRawEncoderDegrees() {
        if (turretEncoder == null) {
            return 0.0;
        }
        double voltage = turretEncoder.getVoltage();
        double maxVoltage = turretEncoder.getMaxVoltage();
        rawEncoderVoltage = voltage;
        return computeEncoderDegreesFromVoltage(voltage, maxVoltage);
    }

    // ── Field-Half & Alliance Pipeline Controls ───────────────────

    /**
     * Selects the alliance / field half and immediately switches the Limelight pipeline
     * (BLUE -> Pipeline 2 / Tag 3, RED -> Pipeline 0 / Tag 4).
     */
    public void setAlliance(String alliance) {
        if ("BLUE".equalsIgnoreCase(alliance)) {
            this.alliance = "BLUE";
            setFieldHalf(FieldHalf.BLUE_SIDE);
        } else {
            this.alliance = "RED";
            setFieldHalf(FieldHalf.RED_SIDE);
        }
    }

    /**
     * Switches the active field half and commands the Limelight to that side's AprilTag pipeline
     * and hive AprilTag ID.
     */
    public void setFieldHalf(FieldHalf half) {
        if (half == null) {
            return;
        }
        this.activeFieldHalf = half;
        int desiredPipe = (half == FieldHalf.BLUE_SIDE) ? blueSidePipelineIndex : redSidePipelineIndex;
        int desiredTag = (half == FieldHalf.BLUE_SIDE) ? blueSideTagId : redSideTagId;
        this.targetGoalX = (half == FieldHalf.BLUE_SIDE) ? blueGoalX : redGoalX;
        this.targetGoalY = (half == FieldHalf.BLUE_SIDE) ? blueGoalY : redGoalY;
        this.pinpointAngleOffsetDeg = 0.0;
        limelightVision.configureTarget(desiredPipe, desiredTag);
    }

    /**
     * Sets the active target hive field coordinates (inches) used by Pinpoint tracking.
     */
    public void setTargetGoal(double goalX, double goalY) {
        this.targetGoalX = goalX;
        this.targetGoalY = goalY;
        this.pinpointAngleOffsetDeg = 0.0;
    }

    public void setRedGoal(double goalX, double goalY) {
        this.redGoalX = goalX;
        this.redGoalY = goalY;
        if (activeFieldHalf == FieldHalf.RED_SIDE) {
            this.targetGoalX = goalX;
            this.targetGoalY = goalY;
            this.pinpointAngleOffsetDeg = 0.0;
        }
    }

    public void setBlueGoal(double goalX, double goalY) {
        this.blueGoalX = goalX;
        this.blueGoalY = goalY;
        if (activeFieldHalf == FieldHalf.BLUE_SIDE) {
            this.targetGoalX = goalX;
            this.targetGoalY = goalY;
            this.pinpointAngleOffsetDeg = 0.0;
        }
    }

    public void setPinpointFallbackEnabled(boolean enabled) {
        this.pinpointFallbackEnabled = enabled;
    }

    public boolean isPinpointFallbackEnabled() {
        return pinpointFallbackEnabled;
    }

    public void resetPinpointOffset() {
        this.pinpointAngleOffsetDeg = 0.0;
    }

    /**
     * Updates the active field half based on the robot's field X coordinate (0..144 inches,
     * midline at 72"). When {@code autoFieldHalfSwitchEnabled} is true and the robot crosses
     * into the other half of the field (past the hysteresis band), the Limelight automatically
     * switches to that side's AprilTag pipeline.
     */
    public void updateFieldHalfFromRobotX(double robotXInches) {
        lastRobotXInches = robotXInches;
        if (!autoFieldHalfSwitchEnabled || Double.isNaN(robotXInches)) {
            return;
        }
        FieldHalf nextHalf = determineFieldHalf(
                robotXInches, activeFieldHalf, fieldMidlineXIn, fieldHalfHysteresisIn);
        if (nextHalf != activeFieldHalf) {
            setFieldHalf(nextHalf);
            resetControllerState();
        }
    }

    public void setAutoFieldHalfSwitchEnabled(boolean enabled) {
        this.autoFieldHalfSwitchEnabled = enabled;
    }

    public boolean isAutoFieldHalfSwitchEnabled() {
        return autoFieldHalfSwitchEnabled;
    }

    public void toggleAutoFieldHalfSwitch() {
        this.autoFieldHalfSwitchEnabled = !this.autoFieldHalfSwitchEnabled;
    }

    public void setSidePipelines(int redSidePipeline, int blueSidePipeline) {
        this.redSidePipelineIndex = redSidePipeline;
        this.blueSidePipelineIndex = blueSidePipeline;
        setFieldHalf(activeFieldHalf);
    }

    /**
     * Commands the Limelight to switch to {@code index}.
     */
    public void setPipelineIndex(int index) {
        limelightVision.setPipelineIndex(index);
    }

    public void resetControllerState() {
        limelightVision.resetFilter();
        lastControlErrorDeg = 0.0;
        commandedTurretPower = 0.0;
        lockedOnTarget = false;
        prevRobotHeadingDeg = Double.NaN;
        chassisHeadingVelDegPerSec = 0.0;
    }

    // ── Master Loop Updates ───────────────────────────────────────

    /**
     * Master loop update using the integrated MelonBotics absolute encoder (if connected)
     * and the currently configured field-half pipeline.
     */
    public void update(boolean autoTrackEnabled, boolean autoFlywheelEnabled, double manualPowerOverride) {
        update(autoTrackEnabled, autoFlywheelEnabled, manualPowerOverride, Double.NaN, Double.NaN, Double.NaN);
    }

    /**
     * Master loop update that also updates automatic field-half pipeline switching from
     * the robot's field X coordinate (0..144 in).
     */
    public void update(boolean autoTrackEnabled,
                       boolean autoFlywheelEnabled,
                       double manualPowerOverride,
                       double robotXInches) {
        update(autoTrackEnabled, autoFlywheelEnabled, manualPowerOverride, robotXInches, Double.NaN, Double.NaN);
    }

    /**
     * Master loop update combining Pinpoint {@link Pose} (field coordinates &amp; heading) with
     * Limelight 3A AprilTag vision.
     */
    public void update(boolean autoTrackEnabled,
                       boolean autoFlywheelEnabled,
                       double manualPowerOverride,
                       Pose robotPose) {
        if (robotPose == null) {
            update(autoTrackEnabled, autoFlywheelEnabled, manualPowerOverride, Double.NaN, Double.NaN, Double.NaN);
        } else {
            update(autoTrackEnabled, autoFlywheelEnabled, manualPowerOverride,
                    robotPose.x(), robotPose.y(), robotPose.heading());
        }
    }

    /**
     * Master loop update combining Pinpoint field pose ({@code robotXInches}, {@code robotYInches},
     * {@code robotHeadingRad}) with Limelight 3A AprilTag vision:
     * <ul>
     *   <li>When the AprilTag is visible: tracks via Limelight optical angle, applies Pinpoint
     *       rotational feedforward, and calibrates Pinpoint's angular bias.</li>
     *   <li>When the AprilTag is not visible: falls back to Pinpoint field coordinates + MelonBotics
     *       encoder to keep the turret aimed at the hive and bring the tag back into view.</li>
     * </ul>
     */
    public void update(boolean autoTrackEnabled,
                       boolean autoFlywheelEnabled,
                       double manualPowerOverride,
                       double robotXInches,
                       double robotYInches,
                       double robotHeadingRad) {
        long nowNs = System.nanoTime();
        double dtSec = (lastUpdateNs > 0L) ? Math.max(0.001, (nowNs - lastUpdateNs) / 1e9) : 0.02;
        lastUpdateNs = nowNs;

        // 1. Update MelonBotics absolute encoder angle
        updateEncoder();
        double currentAngleForLimit = encoderConnected ? turretAngleDeg : Double.NaN;

        // 2. Auto-switch Limelight pipeline based on which half of the field the robot is on
        if (!Double.isNaN(robotXInches)) {
            updateFieldHalfFromRobotX(robotXInches);
        }

        // 3. Compute Pinpoint field-to-hive angle, distance, and chassis rotational velocity
        boolean hasPinpointPose = !Double.isNaN(robotXInches)
                && !Double.isNaN(robotYInches)
                && !Double.isNaN(robotHeadingRad);
        if (hasPinpointPose) {
            double headingDeg = Math.toDegrees(robotHeadingRad);
            lastRobotXInches = robotXInches;
            lastRobotYInches = robotYInches;
            lastRobotHeadingDeg = headingDeg;
            if (!Double.isNaN(prevRobotHeadingDeg)) {
                double dHeadingDeg = LimelightVision.normalizeAngleDeg(headingDeg - prevRobotHeadingDeg);
                double rawVel = dHeadingDeg / dtSec;
                chassisHeadingVelDegPerSec += DEFAULT_HEADING_VEL_FILTER_ALPHA * (rawVel - chassisHeadingVelDegPerSec);
            } else {
                chassisHeadingVelDegPerSec = 0.0;
            }
            prevRobotHeadingDeg = headingDeg;
            pinpointHiveAngleRelRobotDeg = computePinpointHiveAngleRelRobotDeg(
                    robotXInches, robotYInches, headingDeg, targetGoalX, targetGoalY);
            pinpointDistanceInches = computePinpointDistanceInches(
                    robotXInches, robotYInches, targetGoalX, targetGoalY);
        } else {
            lastRobotYInches = Double.NaN;
            lastRobotHeadingDeg = Double.NaN;
            chassisHeadingVelDegPerSec = 0.0;
            pinpointHiveAngleRelRobotDeg = Double.NaN;
            pinpointDistanceInches = Double.NaN;
        }

        // 4. Read AprilTag-relative pose and robot-relative hive angle from LimelightVision
        latestVisionReading = limelightVision.update(currentAngleForLimit);
        boolean targetVisible = latestVisionReading.targetVisible;
        double effectiveDistanceIn = latestVisionReading.distanceInches;

        if (targetVisible) {
            activeTrackingSource = hasPinpointPose
                    ? TrackingSource.LIMELIGHT_AND_PINPOINT
                    : TrackingSource.LIMELIGHT_ONLY;
            aimErrorDeg = latestVisionReading.turretTurnAngleDeg;
            hiveAngleRelRobotDeg = latestVisionReading.hiveAngleRelRobotDeg;
            if (encoderConnected && !Double.isNaN(hiveAngleRelRobotDeg)) {
                targetTurretAngleDeg = Math.max(-turretLimitDeg,
                        Math.min(turretLimitDeg, hiveAngleRelRobotDeg));
            }
            boolean turningFast = hasPinpointPose
                    && Math.abs(chassisHeadingVelDegPerSec) > DEFAULT_FAST_TURN_DEG_PER_SEC;
            if (turningFast && encoderConnected && !Double.isNaN(pinpointHiveAngleRelRobotDeg)) {
                // Vision is stale while turning fast: aim from Pinpoint + learned offset instead
                aimErrorDeg = computePinpointTurnErrorDeg(
                        turretAngleDeg, pinpointHiveAngleRelRobotDeg, pinpointAngleOffsetDeg, turretLimitDeg);
                visionPinpointDiffDeg = Double.NaN;
            } else if (hasPinpointPose && !Double.isNaN(hiveAngleRelRobotDeg) && !Double.isNaN(pinpointHiveAngleRelRobotDeg)) {
                // Cross-check Limelight against Pinpoint and gently calibrate Pinpoint angular bias
                visionPinpointDiffDeg = LimelightVision.normalizeAngleDeg(
                        hiveAngleRelRobotDeg - pinpointHiveAngleRelRobotDeg);
                pinpointAngleOffsetDeg = updatePinpointOffsetDeg(
                        pinpointAngleOffsetDeg, hiveAngleRelRobotDeg, pinpointHiveAngleRelRobotDeg,
                        DEFAULT_PINPOINT_OFFSET_ALPHA, DEFAULT_MAX_PINPOINT_OFFSET_DEG);
            } else {
                visionPinpointDiffDeg = Double.NaN;
            }
        } else if (pinpointFallbackEnabled && hasPinpointPose && encoderConnected
                && !Double.isNaN(pinpointHiveAngleRelRobotDeg)) {
            // Pinpoint coordinate fallback keeps turret aimed at the hive when AprilTag leaves FOV
            activeTrackingSource = TrackingSource.PINPOINT_FALLBACK;
            double correctedHiveAngle = LimelightVision.normalizeAngleDeg(
                    pinpointHiveAngleRelRobotDeg + pinpointAngleOffsetDeg);
            hiveAngleRelRobotDeg = correctedHiveAngle;
            targetTurretAngleDeg = Math.max(-turretLimitDeg, Math.min(turretLimitDeg, correctedHiveAngle));
            aimErrorDeg = computePinpointTurnErrorDeg(
                    turretAngleDeg, pinpointHiveAngleRelRobotDeg, pinpointAngleOffsetDeg, turretLimitDeg);
            visionPinpointDiffDeg = Double.NaN;
            if (!Double.isNaN(pinpointDistanceInches) && pinpointDistanceInches > 1.0) {
                effectiveDistanceIn = pinpointDistanceInches;
            }
        } else {
            activeTrackingSource = TrackingSource.NONE;
            hiveAngleRelRobotDeg = Double.NaN;
            visionPinpointDiffDeg = Double.NaN;
            lockedOnTarget = false;
        }

        // 5. Compute gentle distance-adjusted flywheel RPM from Limelight 3D distance (or Pinpoint fallback)
        if ((targetVisible || activeTrackingSource == TrackingSource.PINPOINT_FALLBACK) && effectiveDistanceIn > 1.0) {
            computedTargetRpm = computeDistanceAdjustedRpm(
                    effectiveDistanceIn, baseRpm, referenceDistanceIn, rpmPerInch, minRpm, maxRpm);
        } else {
            computedTargetRpm = baseRpm;
        }
        if (shooter != null && autoFlywheelEnabled) {
            shooter.setRPM(computedTargetRpm);
        }

        // 6. Manual override takes top priority (and cancels any return-to-zero)
        if (Math.abs(manualPowerOverride) > 1e-3) {
            returningToZero = false;
            resetControllerState();
            double safeManual = applySoftLimit(
                    Math.max(-1.0, Math.min(1.0, manualPowerOverride)),
                    currentAngleForLimit, turretLimitDeg);
            commandedTurretPower = safeManual;
            applyTurretPower(commandedTurretPower);
            trackingStatus = "MANUAL OVERRIDE";
            return;
        }

        // 7. Active Return-to-Zero via MelonBotics absolute encoder
        if (returningToZero) {
            if (!encoderConnected) {
                returningToZero = false;
                commandedTurretPower = 0.0;
                applyTurretPower(0.0);
                trackingStatus = "NO ENCODER (CANNOT ZERO)";
                return;
            }

            // Positive turretAngleDeg is CCW/left; positive error drives CW (+power) back to 0°
            double zeroErrorDeg = turretAngleDeg;
            if (Math.abs(zeroErrorDeg) <= returnToZeroDeadbandDeg) {
                returningToZero = false;
                commandedTurretPower = 0.0;
                lastControlErrorDeg = 0.0;
                applyTurretPower(0.0);
                trackingStatus = "ZEROED (0.0°)";
                return;
            }

            double rawZeroPower = computeTurretPower(
                    zeroErrorDeg, lastControlErrorDeg, commandedTurretPower, dtSec,
                    kP, kD, returnToZeroDeadbandDeg, minPower, maxPower, maxAccelPerSec,
                    invertTurretDirection);
            commandedTurretPower = applySoftLimit(rawZeroPower, currentAngleForLimit, turretLimitDeg);
            lastControlErrorDeg = zeroErrorDeg;
            applyTurretPower(commandedTurretPower);
            trackingStatus = String.format(Locale.US, "ZEROING (%.1f° -> 0°)", turretAngleDeg);
            return;
        }

        // 8. Standby when auto-tracking is disabled
        if (!autoTrackEnabled) {
            commandedTurretPower = 0.0;
            lastControlErrorDeg = aimErrorDeg;
            applyTurretPower(0.0);
            if (targetVisible) {
                trackingStatus = "STANDBY (TAG " + latestVisionReading.tagId + ")";
            } else if (activeTrackingSource == TrackingSource.PINPOINT_FALLBACK) {
                trackingStatus = "STANDBY (PINPOINT)";
            } else {
                trackingStatus = "STANDBY (NO TARGET)";
            }
            return;
        }

        // 9. Neither AprilTag nor Pinpoint fallback available
        if (activeTrackingSource == TrackingSource.NONE) {
            commandedTurretPower = 0.0;
            lockedOnTarget = false;
            applyTurretPower(0.0);
            trackingStatus = limelightVision.isConnected()
                    ? "NO TAG (" + activeFieldHalf + " PIPE " + limelightVision.getPipelineIndex() + ")"
                    : "LIMELIGHT DISCONNECTED";
            return;
        }

        // 10. Closed-loop turret tracking (Limelight + Pinpoint heading FF, or Pinpoint fallback)
        double ffPower = hasPinpointPose
                ? computeHeadingFeedforwardPower(chassisHeadingVelDegPerSec, kHeadingFF, invertTurretDirection)
                : 0.0;
        double pdPower = computeTurretPower(
                aimErrorDeg, lastControlErrorDeg, commandedTurretPower, dtSec,
                kP, kD, deadbandDeg, minPower, maxPower, maxAccelPerSec, invertTurretDirection);
        double combinedPower = Math.max(-maxPower, Math.min(maxPower, pdPower + ffPower));
        commandedTurretPower = applySoftLimit(combinedPower, currentAngleForLimit, turretLimitDeg);
        lastControlErrorDeg = aimErrorDeg;
        lockedOnTarget = Math.abs(aimErrorDeg) <= deadbandDeg;

        applyTurretPower(commandedTurretPower);
        if (activeTrackingSource == TrackingSource.PINPOINT_FALLBACK) {
            trackingStatus = lockedOnTarget ? "PINPOINT LOCKED" : "PINPOINT TRACKING";
        } else {
            String suffix = (activeTrackingSource == TrackingSource.LIMELIGHT_AND_PINPOINT) ? " + PP" : "";
            trackingStatus = (lockedOnTarget ? "LOCKED TAG " : "TRACKING TAG ") + latestVisionReading.tagId + suffix;
        }
    }

    private void applyTurretPower(double power) {
        if (turret == null) {
            return;
        }
        if (power == 0.0) {
            turret.stop();
        } else {
            turret.turn(power);
        }
    }

    // ── Pure Calculation Helpers (Unit-Testable) ──────────────────

    public static double metersToInches(double meters) {
        return LimelightVision.metersToInches(meters);
    }

    /**
     * Converts MelonBotics analog voltage reading to absolute encoder angle in [0, 360) degrees.
     */
    public static double computeEncoderDegreesFromVoltage(double voltage, double maxVoltage) {
        if (maxVoltage <= 0.0) {
            return 0.0;
        }
        double clamped = Math.max(0.0, Math.min(maxVoltage, voltage));
        return (clamped / maxVoltage) * 360.0;
    }

    /**
     * Computes shortest signed delta across the 0°/360° wrap boundary for continuous unwrapping.
     */
    public static double unwrapEncoderDeltaDeg(double currentDeg, double lastDeg) {
        double delta = currentDeg - lastDeg;
        while (delta > 180.0) delta -= 360.0;
        while (delta < -180.0) delta += 360.0;
        return delta;
    }

    /**
     * Converts unwrapped encoder degrees to turret angle degrees relative to the zero reference.
     */
    public static double computeTurretAngleDeg(double unwrappedEncoderDeg,
                                               double zeroEncoderDeg,
                                               double encoderDirection,
                                               double encoderPerTurret) {
        if (encoderPerTurret == 0.0) {
            return 0.0;
        }
        return encoderDirection * (unwrappedEncoderDeg - zeroEncoderDeg) / encoderPerTurret;
    }

    /**
     * Computes horizontal bearing (degrees, +right / -left) from the AprilTag's 3D position
     * relative to the camera ({@code targetPoseCameraSpace}). Falls back to {@code fallbackTxDeg}
     * if 3D depth {@code tagForwardMeters} is unavailable.
     */
    public static double computeBearingFromCameraSpace(double tagRightMeters,
                                                       double tagForwardMeters,
                                                       double fallbackTxDeg) {
        return LimelightVision.computeBearingFromCameraSpace(tagRightMeters, tagForwardMeters, fallbackTxDeg);
    }

    /**
     * Computes aim error in degrees relative to the AprilTag bearing and optional static trim.
     */
    public static double computeAimErrorDeg(double bearingDeg, double staticOffsetDeg) {
        return LimelightVision.computeTurretTurnAngleDeg(bearingDeg, staticOffsetDeg);
    }

    /**
     * Determines which half of the 144" field the robot is on, with a hysteresis deadband
     * around the midline (72") to prevent pipeline flickering on the center line.
     */
    public static FieldHalf determineFieldHalf(double robotXInches,
                                               FieldHalf currentHalf,
                                               double midlineXInches,
                                               double hysteresisInches) {
        double safeHyst = Math.max(0.0, hysteresisInches);
        if (currentHalf == FieldHalf.BLUE_SIDE) {
            return (robotXInches < midlineXInches - safeHyst) ? FieldHalf.RED_SIDE : FieldHalf.BLUE_SIDE;
        }
        if (currentHalf == FieldHalf.RED_SIDE) {
            return (robotXInches > midlineXInches + safeHyst) ? FieldHalf.BLUE_SIDE : FieldHalf.RED_SIDE;
        }
        return (robotXInches >= midlineXInches) ? FieldHalf.BLUE_SIDE : FieldHalf.RED_SIDE;
    }

    public static int computeDistanceAdjustedRpm(double distanceIn,
                                                 int baseRpm,
                                                 double refDistanceIn,
                                                 double rpmPerInch,
                                                 int minRpm,
                                                 int maxRpm) {
        double raw = baseRpm + (distanceIn - refDistanceIn) * rpmPerInch;
        double clamped = Math.max(minRpm, Math.min(maxRpm, raw));
        return (int) Math.round(clamped);
    }

    public static double computeTurretPower(double errorDeg,
                                            double prevErrorDeg,
                                            double prevPower,
                                            double dtSec,
                                            double kP,
                                            double kD,
                                            double deadbandDeg,
                                            double minPower,
                                            double maxPower,
                                            double maxAccelPerSec,
                                            boolean invertDirection) {
        if (Math.abs(errorDeg) <= deadbandDeg) {
            return 0.0;
        }

        double safeDt = Math.max(0.001, dtSec);
        double derivative = (errorDeg - prevErrorDeg) / safeDt;
        double rawPower = (kP * errorDeg) + (kD * derivative);

        if (invertDirection) {
            rawPower = -rawPower;
        }

        if (Math.abs(rawPower) > 1e-4 && Math.abs(rawPower) < minPower) {
            rawPower = Math.signum(rawPower) * minPower;
        }

        rawPower = Math.max(-maxPower, Math.min(maxPower, rawPower));

        double maxDelta = Math.max(0.01, maxAccelPerSec * safeDt);
        double delta = rawPower - prevPower;
        if (Math.abs(delta) > maxDelta) {
            rawPower = prevPower + Math.signum(delta) * maxDelta;
        }

        return rawPower;
    }

    public static double applySoftLimit(double power, double currentTurretDeg, double turretLimitDeg) {
        if (Double.isNaN(currentTurretDeg) || Double.isInfinite(turretLimitDeg) || turretLimitDeg <= 0.0) {
            return power;
        }
        if (currentTurretDeg <= -turretLimitDeg && power > 0.0) {
            return 0.0;
        }
        if (currentTurretDeg >= turretLimitDeg && power < 0.0) {
            return 0.0;
        }
        return power;
    }

    /**
     * Computes the angle of the target hive with respect to the robot chassis (+CCW/left, 0° forward)
     * from Pinpoint odometry coordinates and heading.
     */
    public static double computePinpointHiveAngleRelRobotDeg(double robotX,
                                                             double robotY,
                                                             double robotHeadingDeg,
                                                             double goalX,
                                                             double goalY) {
        if (Double.isNaN(robotX) || Double.isNaN(robotY) || Double.isNaN(robotHeadingDeg)
                || Double.isNaN(goalX) || Double.isNaN(goalY)) {
            return Double.NaN;
        }
        double fieldAngleDeg = Math.toDegrees(Math.atan2(goalY - robotY, goalX - robotX));
        return LimelightVision.normalizeAngleDeg(fieldAngleDeg - robotHeadingDeg);
    }

    /**
     * Computes planar distance (inches) from Pinpoint robot coordinates to target hive coordinates.
     */
    public static double computePinpointDistanceInches(double robotX, double robotY, double goalX, double goalY) {
        if (Double.isNaN(robotX) || Double.isNaN(robotY) || Double.isNaN(goalX) || Double.isNaN(goalY)) {
            return Double.NaN;
        }
        return Math.hypot(goalX - robotX, goalY - robotY);
    }

    /**
     * Computes turret turn error (+CW/right, -CCW/left) from Pinpoint's hive angle and the current
     * turret encoder angle, clamping the target turret angle inside {@code ±turretLimitDeg}.
     */
    public static double computePinpointTurnErrorDeg(double currentTurretAngleDeg,
                                                     double pinpointHiveAngleRelRobotDeg,
                                                     double pinpointOffsetDeg,
                                                     double turretLimitDeg) {
        double corrected = LimelightVision.normalizeAngleDeg(pinpointHiveAngleRelRobotDeg + pinpointOffsetDeg);
        double clampedTarget = (turretLimitDeg > 0.0)
                ? Math.max(-turretLimitDeg, Math.min(turretLimitDeg, corrected))
                : corrected;
        return currentTurretAngleDeg - clampedTarget;
    }

    /**
     * Computes rotational feedforward power to counter-rotate the turret as the robot chassis spins.
     * Positive chassis heading velocity (CCW) requires positive turret power (CW) to stay on target.
     */
    public static double computeHeadingFeedforwardPower(double headingVelDegPerSec,
                                                        double kHeadingFF,
                                                        boolean invertDirection) {
        if (Double.isNaN(headingVelDegPerSec) || kHeadingFF == 0.0) {
            return 0.0;
        }
        double ff = kHeadingFF * headingVelDegPerSec;
        if (invertDirection) {
            ff = -ff;
        }
        return Math.max(-0.35, Math.min(0.35, ff));
    }

    /**
     * Smoothly updates the Pinpoint angular bias estimate from Limelight observations so that
     * Pinpoint fallback takes over seamlessly if the AprilTag leaves the camera FOV.
     */
    public static double updatePinpointOffsetDeg(double currentOffsetDeg,
                                                 double limelightHiveAngleRelRobotDeg,
                                                 double pinpointHiveAngleRelRobotDeg,
                                                 double alpha,
                                                 double maxOffsetDeg) {
        if (Double.isNaN(limelightHiveAngleRelRobotDeg) || Double.isNaN(pinpointHiveAngleRelRobotDeg)) {
            return currentOffsetDeg;
        }
        double diff = LimelightVision.normalizeAngleDeg(limelightHiveAngleRelRobotDeg - pinpointHiveAngleRelRobotDeg);
        double blended = alpha * diff + (1.0 - alpha) * currentOffsetDeg;
        double limit = Math.abs(maxOffsetDeg);
        return Math.max(-limit, Math.min(limit, blended));
    }

    // ── Live-Tuning Getters & Setters ─────────────────────────────

    public double getStaticOffsetDeg() { return limelightVision.getStaticOffsetDeg(); }
    public void setStaticOffsetDeg(double deg) { limelightVision.setStaticOffsetDeg(deg); }
    public void adjustStaticOffsetDeg(double deltaDeg) { limelightVision.adjustStaticOffsetDeg(deltaDeg); }

    public boolean isInvertTurretDirection() { return invertTurretDirection; }
    public void setInvertTurretDirection(boolean invert) { this.invertTurretDirection = invert; }
    public void toggleInvertTurretDirection() { this.invertTurretDirection = !this.invertTurretDirection; }

    public double getTurretLimitDeg() { return turretLimitDeg; }
    public void setTurretLimitDeg(double limitDeg) { this.turretLimitDeg = Math.abs(limitDeg); }

    public double getEncoderPerTurret() { return encoderPerTurret; }
    public void setEncoderPerTurret(double ratio) { this.encoderPerTurret = ratio; }

    public double getEncoderDirection() { return encoderDirection; }
    public void setEncoderDirection(double dir) { this.encoderDirection = (dir >= 0) ? 1.0 : -1.0; }

    public int getBaseRpm() { return baseRpm; }
    public void setBaseRpm(int baseRpm) { this.baseRpm = baseRpm; }
    public double getRpmPerInch() { return rpmPerInch; }
    public void setRpmPerInch(double rpmPerInch) { this.rpmPerInch = rpmPerInch; }

    // ── State Accessors ───────────────────────────────────────────

    public LimelightVision getLimelightVision() { return limelightVision; }
    public LimelightVision.AprilTagReading getLatestVisionReading() { return latestVisionReading; }
    public double getTurretTurnAngleDeg() { return aimErrorDeg; }
    public double getHiveAngleRelRobotDeg() { return hiveAngleRelRobotDeg; }
    public TrackingSource getActiveTrackingSource() { return activeTrackingSource; }
    public double getPinpointHiveAngleRelRobotDeg() { return pinpointHiveAngleRelRobotDeg; }
    public double getPinpointDistanceInches() { return pinpointDistanceInches; }
    public double getPinpointAngleOffsetDeg() { return pinpointAngleOffsetDeg; }
    public double getVisionPinpointDiffDeg() { return visionPinpointDiffDeg; }
    public double getTargetGoalX() { return targetGoalX; }
    public double getTargetGoalY() { return targetGoalY; }

    public String getAlliance() { return alliance; }
    public FieldHalf getActiveFieldHalf() { return activeFieldHalf; }
    public int getPipelineIndex() { return limelightVision.getPipelineIndex(); }
    public int getActiveLimelightPipeline() { return limelightVision.getActiveLimelightPipeline(); }
    public boolean isLimelightConnected() { return limelightVision.isConnected(); }
    public boolean isEncoderConnected() { return encoderConnected; }
    public double getTurretAngleDeg() { return turretAngleDeg; }
    public double getTargetTurretAngleDeg() { return targetTurretAngleDeg; }
    public double getRawEncoderDeg() { return rawEncoderDeg; }
    public double getRawEncoderVoltage() { return rawEncoderVoltage; }
    public boolean isResultValid() { return latestVisionReading.resultValid; }
    public boolean isTargetVisible() { return latestVisionReading.targetVisible; }
    public int getLockedTagId() { return latestVisionReading.tagId; }
    public List<Integer> getVisibleTagIds() { return latestVisionReading.visibleTagIds; }
    public double getRawTxDeg() { return latestVisionReading.rawTxDeg; }
    public double getRawBearingDeg() { return latestVisionReading.rawBearingDeg; }
    public double getFilteredBearingDeg() { return latestVisionReading.filteredBearingDeg; }
    public double getTagRightIn() { return latestVisionReading.tagRightIn; }
    public double getTagForwardIn() { return latestVisionReading.tagForwardIn; }
    public double getRobotRelTagXIn() { return latestVisionReading.camRelTagXIn; }
    public double getRobotRelTagZIn() { return latestVisionReading.camRelTagZIn; }
    public double getRobotRelTagYawDeg() { return latestVisionReading.camRelTagYawDeg; }
    public double getTargetArea() { return latestVisionReading.targetArea; }
    public double getAimErrorDeg() { return aimErrorDeg; }
    public double getDistanceInches() { return latestVisionReading.distanceInches; }
    public double getCommandedTurretPower() { return commandedTurretPower; }
    public int getComputedTargetRpm() { return computedTargetRpm; }
    public boolean isLockedOnTarget() { return lockedOnTarget; }
    public String getTrackingStatus() { return trackingStatus; }

    /**
     * Emits Limelight AprilTag-relative, field-half pipeline, MelonBotics encoder,
     * and distance-RPM telemetry.
     */
    public void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;

        telemetry.addLine("=== APRILTAG + PINPOINT TURRET TRACKER ===");
        telemetry.addData("Tracker Status", "%s | Source=%s | Side=%s | AutoHalf=%s",
                trackingStatus,
                activeTrackingSource,
                activeFieldHalf,
                autoFieldHalfSwitchEnabled ? "ON" : "OFF");
        telemetry.addData("Pinpoint Hive", String.format(Locale.US,
                "Goal=(%.0f,%.0f) | HiveRelRobot=%s | Dist=%s | Offset=%+.2f° | LL-PP=%s",
                targetGoalX, targetGoalY,
                LimelightVision.formatAngleDeg(pinpointHiveAngleRelRobotDeg),
                Double.isNaN(pinpointDistanceInches) ? "--" : String.format(Locale.US, "%.1f\"", pinpointDistanceInches),
                pinpointAngleOffsetDeg,
                LimelightVision.formatAngleDeg(visionPinpointDiffDeg)));
        limelightVision.addTelemetry(telemetry);
        telemetry.addData("Melon Encoder", encoderConnected
                ? String.format(Locale.US, "angle=%.1f° / ±%.0f° (raw=%.1f° %.2fV)%s",
                        turretAngleDeg, turretLimitDeg, rawEncoderDeg, rawEncoderVoltage,
                        returningToZero ? " [ZEROING]" : "")
                : "NOT CONNECTED");
        telemetry.addData("Turret Aim", String.format(Locale.US,
                "turn=%.2f° | hiveRelRobot=%s | offset=%.2f° | pwr=%.3f | inv=%s | %s",
                aimErrorDeg,
                LimelightVision.formatAngleDeg(hiveAngleRelRobotDeg),
                limelightVision.getStaticOffsetDeg(), commandedTurretPower,
                invertTurretDirection ? "YES" : "NO",
                lockedOnTarget ? "LOCKED" : "MOVING"));

        int rpmDelta = computedTargetRpm - baseRpm;
        double actualVel = (shooter != null) ? shooter.getVelocity() : 0.0;
        telemetry.addData("Distance & RPM", String.format(Locale.US,
                "dist=%.1f in | target=%d RPM (%+d) | actual=%.1f",
                latestVisionReading.distanceInches, computedTargetRpm, rpmDelta, actualVel));
    }
}
