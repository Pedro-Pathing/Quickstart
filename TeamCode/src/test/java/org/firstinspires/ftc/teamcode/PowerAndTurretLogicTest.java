package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import java.util.Collections;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Map;

import static org.junit.Assert.*;

/**
 * JVM JUnit 4 unit tests for {@link VoltageCargoTracker} power-drain helpers
 * and {@link TurretTracker} pure math and state helpers.
 */
public class PowerAndTurretLogicTest {

    // ═══════════════════════════════════════════════════════════════
    //  VoltageCargoTracker Power Drain Monitor Tests
    // ═══════════════════════════════════════════════════════════════

    @Test
    public void testPowerDrainMonitorPureMath() {
        assertEquals(24.0, VoltageCargoTracker.computeWatts(12.0, 2.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeWatts(-1.0, 2.0), 1e-6);

        assertEquals(1.5, VoltageCargoTracker.computeUnaccountedAmps(5.5, 4.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeUnaccountedAmps(3.0, 4.0), 1e-6);

        assertEquals(25.0, VoltageCargoTracker.computeSharePercent(2.5, 10.0), 1e-6);
        assertEquals(0.0, VoltageCargoTracker.computeSharePercent(2.5, 0.0), 1e-6);

        // 3.6 A for 1000 ms = 3.6 * 1000 / 3600 = 1.0 mAh
        assertEquals(1.0, VoltageCargoTracker.computeDeltaMah(3.6, 1000L), 1e-6);

        // Idle drain detection
        assertTrue(VoltageCargoTracker.isIdleDrain(0.0, 1.5));
        assertFalse(VoltageCargoTracker.isIdleDrain(0.0, 0.4));
        assertFalse(VoltageCargoTracker.isIdleDrain(0.5, 5.0));

        // 0.6 V drop over 30 seconds -> 1.2 V/min
        assertEquals(1.2, VoltageCargoTracker.computeVoltageDropRatePerMin(12.6, 12.0, 30000L), 1e-6);
    }

    @Test
    public void testPowerDrainMonitorProcessSampleAndCulpritDetection() {
        VoltageCargoTracker monitor = new VoltageCargoTracker(null, null, 50L);

        List<VoltageCargoTracker.HubReading> hubs1 = Collections.singletonList(
                new VoltageCargoTracker.HubReading("Control Hub", 173, 12.5, 5.02, 10.0, 34.0));
        Map<String, Double> amps1 = new LinkedHashMap<>();
        amps1.put("shooterMotor", 4.0);
        amps1.put("turretMotor", 2.0);
        amps1.put("intakeMotor", 1.5);
        Map<String, Double> powers1 = new LinkedHashMap<>();
        powers1.put("shooterMotor", 0.8);
        powers1.put("turretMotor", 0.0); // idle drain!
        powers1.put("intakeMotor", 0.5);

        monitor.processPowerSample(1000L, hubs1, 12.5, amps1, powers1);

        assertEquals(12.5, monitor.getBusVoltage(), 1e-6);
        assertEquals(10.0, monitor.getTotalHubAmps(), 1e-6);
        assertEquals(125.0, monitor.getTotalWatts(), 1e-6);
        assertEquals(2.5, monitor.getAuxStats().currentAmps, 1e-6);
        assertTrue(monitor.getAuxStats().idleDrainFlag); // >= 2.0 A aux warning
        assertTrue(monitor.getMotorStats().get("turretMotor").idleDrainFlag);
        assertFalse(monitor.getMotorStats().get("shooterMotor").idleDrainFlag);
        assertEquals("shooterMotor", monitor.getTopCurrentComponent().name);

        // Second sample 10 seconds later with voltage drop to 12.0 V
        List<VoltageCargoTracker.HubReading> hubs2 = Collections.singletonList(
                new VoltageCargoTracker.HubReading("Control Hub", 173, 12.0, 5.01, 10.0, 35.0));
        monitor.processPowerSample(11000L, hubs2, 12.0, amps1, powers1);

        assertEquals(12.0, monitor.getMinVoltage(), 1e-6);
        assertEquals(0.5, monitor.getVoltageDrop(), 1e-6);
        assertEquals(3.0, monitor.getDrainRateVoltsPerMin(), 1e-6);
        assertTrue(monitor.getTotalMah() > 0.0);
        assertEquals("shooterMotor", monitor.getTopEnergyComponent().name);
    }

    @Test
    public void testPowerDrainSeparatesI2cGpioAndServosUsb() {
        VoltageCargoTracker monitor = new VoltageCargoTracker(null, null, 50L);
        // Total hub = 4.0 A, motors = 1.0 A -> Aux total = 3.0 A split into I2C = 0.6 A, GPIO = 0.2 A, Servos/USB = 2.2 A
        List<VoltageCargoTracker.HubReading> hubs = Collections.singletonList(
                new VoltageCargoTracker.HubReading("Control Hub", 173, 12.2, 4.95, 4.0, 35.0, 0.6, 0.2));
        Map<String, Double> amps = Collections.singletonMap("turretMotor", 1.0);
        Map<String, Double> powers = Collections.singletonMap("turretMotor", 0.3);

        monitor.processPowerSample(1000L, hubs, 12.2, amps, powers);

        assertEquals(3.0, monitor.getAuxStats().currentAmps, 1e-6);
        assertEquals(0.6, monitor.getI2cBusStats().currentAmps, 1e-6);
        assertTrue(monitor.getI2cBusStats().idleDrainFlag);  // >= 0.5 A high I2C alert
        assertEquals(0.2, monitor.getGpioBusStats().currentAmps, 1e-6);
        assertFalse(monitor.getGpioBusStats().idleDrainFlag);
        assertEquals(2.2, monitor.getServoUsbStats().currentAmps, 1e-6);
        assertTrue(monitor.getServoUsbStats().idleDrainFlag); // >= 2.0 A high Servo/USB alert
        assertEquals("Servos/USB (Limelight)", monitor.getTopCurrentComponent().name);
    }

    // ═══════════════════════════════════════════════════════════════
    //  TurretTracker Tests
    // ═══════════════════════════════════════════════════════════════

    @Test
    public void testSoftLimitProtection() {
        // At -170 deg, positive power (clockwise, further negative) is blocked; negative power allowed
        assertEquals(0.0, TurretTracker.applySoftLimit(0.4, -170.0, 170.0), 1e-6);
        assertEquals(-0.4, TurretTracker.applySoftLimit(-0.4, -170.0, 170.0), 1e-6);

        // At +170 deg, negative power (CCW, further positive) is blocked; positive power allowed
        assertEquals(0.0, TurretTracker.applySoftLimit(-0.4, 170.0, 170.0), 1e-6);
        assertEquals(0.4, TurretTracker.applySoftLimit(0.4, 170.0, 170.0), 1e-6);

        // NaN angle (no encoder attached) passes power through unchanged
        assertEquals(0.4, TurretTracker.applySoftLimit(0.4, Double.NaN, 170.0), 1e-6);
    }

    @Test
    public void testMelonBoticsEncoderUnwrapAndTurretAngle() {
        // 1.65 V out of 3.3 V -> 180 deg
        assertEquals(180.0, TurretTracker.computeEncoderDegreesFromVoltage(1.65, 3.3), 1e-6);
        assertEquals(0.0, TurretTracker.computeEncoderDegreesFromVoltage(0.0, 3.3), 1e-6);
        assertEquals(360.0, TurretTracker.computeEncoderDegreesFromVoltage(3.3, 3.3), 1e-6);

        // Wraparound across 355° -> 5° is +10°, and 5° -> 355° is -10°
        assertEquals(10.0, TurretTracker.unwrapEncoderDeltaDeg(5.0, 355.0), 1e-6);
        assertEquals(-10.0, TurretTracker.unwrapEncoderDeltaDeg(355.0, 5.0), 1e-6);

        // 275 deg of encoder travel at 2.75:1 gear ratio = 100 deg of turret travel
        assertEquals(100.0, TurretTracker.computeTurretAngleDeg(375.0, 100.0, 1.0, 2.75), 1e-6);
        assertEquals(-100.0, TurretTracker.computeTurretAngleDeg(375.0, 100.0, -1.0, 2.75), 1e-6);
    }

    @Test
    public void testAprilTagRelativeBearingAndAimError() {
        // Tag 1m right, 1m forward -> +45 deg bearing
        assertEquals(45.0, TurretTracker.computeBearingFromCameraSpace(1.0, 1.0, 0.0), 1e-6);

        // Tag 1m left, 1m forward -> -45 deg bearing
        assertEquals(-45.0, TurretTracker.computeBearingFromCameraSpace(-1.0, 1.0, 0.0), 1e-6);

        // Tag dead ahead -> 0 deg
        assertEquals(0.0, TurretTracker.computeBearingFromCameraSpace(0.0, 2.0, 99.0), 1e-6);

        // Invalid/zero depth falls back to 2D tx
        assertEquals(12.5, TurretTracker.computeBearingFromCameraSpace(0.0, 0.0, 12.5), 1e-6);

        // Aim error applies static trim offset
        assertEquals(10.0, TurretTracker.computeAimErrorDeg(12.0, 2.0), 1e-6);
        assertEquals(-7.0, TurretTracker.computeAimErrorDeg(-5.0, 2.0), 1e-6);
    }

    @Test
    public void testFieldHalfAutomaticPipelineSwitchingWithHysteresis() {
        // On RED_SIDE, stays RED_SIDE within hysteresis band (72 +/- 3 -> up to 75)
        assertEquals(TurretTracker.FieldHalf.RED_SIDE,
                TurretTracker.determineFieldHalf(74.0, TurretTracker.FieldHalf.RED_SIDE, 72.0, 3.0));
        // Crosses past 75 -> switches to BLUE_SIDE
        assertEquals(TurretTracker.FieldHalf.BLUE_SIDE,
                TurretTracker.determineFieldHalf(76.0, TurretTracker.FieldHalf.RED_SIDE, 72.0, 3.0));

        // On BLUE_SIDE, stays BLUE_SIDE down to 69
        assertEquals(TurretTracker.FieldHalf.BLUE_SIDE,
                TurretTracker.determineFieldHalf(70.0, TurretTracker.FieldHalf.BLUE_SIDE, 72.0, 3.0));
        // Crosses below 69 -> switches to RED_SIDE
        assertEquals(TurretTracker.FieldHalf.RED_SIDE,
                TurretTracker.determineFieldHalf(68.0, TurretTracker.FieldHalf.BLUE_SIDE, 72.0, 3.0));

        // Integration check on TurretTracker instance: crossing Y = 72" switches to SAME alliance's other hive
        // RED: Y < 72" -> Pipe 0, Y > 72" -> Pipe 4
        TurretTracker tracker = new TurretTracker(null, null, null);
        tracker.setAlliance("RED");
        tracker.setAutoFieldHalfSwitchEnabled(true);
        assertEquals(Robot.PIPELINE_ID_RED, tracker.getPipelineIndex()); // Pipe 0

        tracker.updateFieldHalfFromRobotY(90.0);
        assertEquals("RED", tracker.getAlliance());
        assertEquals(TurretTracker.FieldHalf.BLUE_SIDE, tracker.getActiveFieldHalf());
        assertEquals(Robot.PIPELINE_ID_RED_2, tracker.getPipelineIndex()); // Pipe 4

        tracker.updateFieldHalfFromRobotY(50.0);
        assertEquals("RED", tracker.getAlliance());
        assertEquals(TurretTracker.FieldHalf.RED_SIDE, tracker.getActiveFieldHalf());
        assertEquals(Robot.PIPELINE_ID_RED, tracker.getPipelineIndex()); // Pipe 0

        // BLUE: Y > 72" -> Pipe 3, Y < 72" -> Pipe 2
        tracker.setAlliance("BLUE");
        assertEquals(Robot.PIPELINE_ID_BLUE_2, tracker.getPipelineIndex()); // Pipe 3
        tracker.updateFieldHalfFromRobotY(50.0);
        assertEquals("BLUE", tracker.getAlliance());
        assertEquals(Robot.PIPELINE_ID_BLUE, tracker.getPipelineIndex()); // Pipe 2
        tracker.updateFieldHalfFromRobotY(90.0);
        assertEquals("BLUE", tracker.getAlliance());
        assertEquals(Robot.PIPELINE_ID_BLUE_2, tracker.getPipelineIndex()); // Pipe 3
    }

    @Test
    public void testReturnToZeroSafelyCancelsWithoutEncoder() {
        TurretTracker tracker = new TurretTracker(null, null, null);
        assertFalse(tracker.isEncoderConnected());
        tracker.requestReturnToZero();
        assertFalse(tracker.isReturningToZero());
        assertTrue(tracker.getTrackingStatus().contains("NO ENCODER"));
    }

    // ═══════════════════════════════════════════════════════════════
    //  HiveStatusChecker Tests
    // ═══════════════════════════════════════════════════════════════

    @Test
    public void testHiveStatusCheckerDetectsHiveUp() {
        HiveStatusChecker checker = new HiveStatusChecker(700.0, 3);
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(false, 50.0));
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(true, 100.0));
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(true, 150.0));
        // 3rd valid detection immediately confirms hive is still UP
        assertEquals(HiveStatusChecker.HiveStatus.UP, checker.update(true, 200.0));
        assertEquals(3, checker.getDetectedFrames());
        // Latches UP even on later frames
        assertEquals(HiveStatusChecker.HiveStatus.UP, checker.update(false, 800.0));
    }

    @Test
    public void testHiveStatusCheckerDetectsHiveDownOnTimeout() {
        HiveStatusChecker checker = new HiveStatusChecker(700.0, 3);
        // 1-2 stray detections should not trigger UP
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(true, 100.0));
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(false, 350.0));
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.update(true, 500.0));
        // Window expires below threshold -> hive is DOWN
        assertEquals(HiveStatusChecker.HiveStatus.DOWN, checker.update(false, 700.0));

        // Reset clears counters and allows fresh check
        checker.reset();
        assertEquals(HiveStatusChecker.HiveStatus.CHECKING, checker.getLastStatus());
        assertEquals(0, checker.getDetectedFrames());
        assertEquals(0, checker.getSampleCount());
    }

    @Test
    public void testGentleDistanceAdjustedRpm() {
        int base = 1525;
        double ref = 72.0;
        double slope = 2.5;
        int minRpm = 1400;
        int maxRpm = 1650;

        // At reference distance -> base RPM
        assertEquals(1525, TurretTracker.computeDistanceAdjustedRpm(72.0, base, ref, slope, minRpm, maxRpm));

        // 20 inches farther -> slight +50 RPM increase
        assertEquals(1575, TurretTracker.computeDistanceAdjustedRpm(92.0, base, ref, slope, minRpm, maxRpm));

        // 20 inches closer -> slight -50 RPM decrease
        assertEquals(1475, TurretTracker.computeDistanceAdjustedRpm(52.0, base, ref, slope, minRpm, maxRpm));

        // Clamped at extremes
        assertEquals(minRpm, TurretTracker.computeDistanceAdjustedRpm(10.0, base, ref, slope, minRpm, maxRpm));
        assertEquals(maxRpm, TurretTracker.computeDistanceAdjustedRpm(200.0, base, ref, slope, minRpm, maxRpm));
    }

    @Test
    public void testTurretPowerDeadbandClampingAndInversion() {
        // Inside deadband -> 0.0
        double inDeadband = TurretTracker.computeTurretPower(
                0.5, 0.5, 0.0, 0.02, 0.025, 0.0, 1.0, 0.08, 0.55, 2.0, false);
        assertEquals(0.0, inDeadband, 1e-6);

        // Positive error -> positive power (with min-power floor and accel limit)
        double posPower = TurretTracker.computeTurretPower(
                10.0, 10.0, 0.2, 0.05, 0.025, 0.0, 1.0, 0.08, 0.55, 5.0, false);
        assertEquals(0.25, posPower, 1e-6);

        // Inverted direction flips sign
        double invPower = TurretTracker.computeTurretPower(
                10.0, 10.0, -0.2, 0.05, 0.025, 0.0, 1.0, 0.08, 0.55, 5.0, true);
        assertEquals(-0.25, invPower, 1e-6);

        // Huge error clamped to maxPower
        double clamped = TurretTracker.computeTurretPower(
                60.0, 60.0, 0.5, 0.1, 0.025, 0.0, 1.0, 0.08, 0.55, 10.0, false);
        assertEquals(0.55, clamped, 1e-6);
    }

    @Test
    public void testAllianceSwitchesPipeline() {
        // Red pipelines: 0 and 4 | Blue pipelines: 2 and 3
        assertEquals(2, Robot.PIPELINE_ID_BLUE);
        assertEquals(3, Robot.PIPELINE_ID_BLUE_2);
        assertEquals(0, Robot.PIPELINE_ID_RED);
        assertEquals(4, Robot.PIPELINE_ID_RED_2);

        TurretTracker tracker = new TurretTracker(null, null, null);
        assertNotNull(tracker.getLimelightVision());
        assertTrue(Double.isNaN(tracker.getHiveAngleRelRobotDeg()));

        tracker.setAlliance("BLUE");
        assertEquals("BLUE", tracker.getAlliance());
        assertEquals(3, tracker.getPipelineIndex()); // BLUE starts on Y >= 72" -> Pipe 3
        assertEquals(LimelightVision.ANY_TAG_ID, tracker.getLimelightVision().getTargetTagId());

        // Direct select Blue hive 1 (Pipe 2, Y < 72")
        tracker.setHiveTarget(TurretTracker.FieldHalf.BLUE_SIDE, Robot.PIPELINE_ID_BLUE,
                TurretTracker.DEFAULT_BLUE_GOAL_X, TurretTracker.DEFAULT_BLUE_GOAL_Y);
        assertEquals(2, tracker.getPipelineIndex());
        assertEquals(TurretTracker.DEFAULT_BLUE_GOAL_X, tracker.getTargetGoalX(), 1e-6);

        tracker.setAlliance("RED");
        assertEquals("RED", tracker.getAlliance());
        assertEquals(0, tracker.getPipelineIndex());
        assertEquals(LimelightVision.ANY_TAG_ID, tracker.getLimelightVision().getTargetTagId());
        assertEquals(TurretTracker.DEFAULT_RED_GOAL_X, tracker.getTargetGoalX(), 1e-6);
        assertEquals(TurretTracker.DEFAULT_RED_GOAL_Y, tracker.getTargetGoalY(), 1e-6);

        // Switch to secondary Red hive (Pipe 4)
        tracker.setHiveTarget(TurretTracker.FieldHalf.RED_SIDE, Robot.PIPELINE_ID_RED_2,
                TurretTracker.DEFAULT_RED_GOAL_2_X, TurretTracker.DEFAULT_RED_GOAL_2_Y);
        assertEquals(4, tracker.getPipelineIndex());
        assertEquals(TurretTracker.DEFAULT_RED_GOAL_2_X, tracker.getTargetGoalX(), 1e-6);
    }

    @Test
    public void testPinpointHiveAngleAndDistance() {
        // Robot at (57, 8) facing +Y (90 deg), Red Hive at (57, 118) -> straight ahead (0 deg), dist 110 in
        assertEquals(0.0,
                TurretTracker.computePinpointHiveAngleRelRobotDeg(57.0, 8.0, 90.0, 57.0, 118.0), 1e-6);
        assertEquals(110.0,
                TurretTracker.computePinpointDistanceInches(57.0, 8.0, 57.0, 118.0), 1e-6);

        // Robot at (0, 0) facing +X (0 deg), hive at (10, 10) -> +45 deg CCW (left)
        assertEquals(45.0,
                TurretTracker.computePinpointHiveAngleRelRobotDeg(0.0, 0.0, 0.0, 10.0, 10.0), 1e-6);

        // Robot at (0, 0) facing +Y (90 deg), hive at (10, 10) -> -45 deg CW (right)
        assertEquals(-45.0,
                TurretTracker.computePinpointHiveAngleRelRobotDeg(0.0, 0.0, 90.0, 10.0, 10.0), 1e-6);

        // NaN safety
        assertTrue(Double.isNaN(
                TurretTracker.computePinpointHiveAngleRelRobotDeg(Double.NaN, 0.0, 0.0, 57.0, 118.0)));
    }

    @Test
    public void testPinpointTurnErrorHeadingFeedforwardAndOffsetCalibration() {
        // Turret at 0 deg, hive at +30 deg CCW -> error is -30 deg (turn CCW)
        assertEquals(-30.0, TurretTracker.computePinpointTurnErrorDeg(0.0, 30.0, 0.0, 170.0), 1e-6);

        // Turret at +30 deg CCW, hive at +20 deg CCW -> error is +10 deg (turn CW)
        assertEquals(10.0, TurretTracker.computePinpointTurnErrorDeg(30.0, 20.0, 0.0, 170.0), 1e-6);

        // Clamped to +/-170 deg soft limit
        assertEquals(-170.0, TurretTracker.computePinpointTurnErrorDeg(0.0, 180.0, 0.0, 170.0), 1e-6);

        // Positive chassis CCW rotation (+100 deg/s) -> positive CW turret feedforward power
        assertEquals(0.12, TurretTracker.computeHeadingFeedforwardPower(100.0, 0.0012, false), 1e-6);
        assertEquals(-0.12, TurretTracker.computeHeadingFeedforwardPower(100.0, 0.0012, true), 1e-6);

        // Limelight-to-Pinpoint offset calibration smoothly learns bias and clamps at maxOffsetDeg
        double offset = TurretTracker.updatePinpointOffsetDeg(0.0, 25.0, 20.0, 0.20, 25.0);
        assertEquals(1.0, offset, 1e-6);
        double clamped = TurretTracker.updatePinpointOffsetDeg(24.0, 60.0, 0.0, 0.50, 25.0);
        assertEquals(25.0, clamped, 1e-6);
    }

    @Test
    public void testAntiJitterVelocityDampingHysteresisAndVisionGrace() {
        // Hysteresis lock: locks at <= 1.5 deg, stays locked up to 2.5 deg, unlocks above 2.5 deg
        assertFalse(TurretTracker.updateLockedState(false, 2.0, 1.5, 2.5));
        assertTrue(TurretTracker.updateLockedState(false, 1.4, 1.5, 2.5));
        assertTrue(TurretTracker.updateLockedState(true, 2.2, 1.5, 2.5));
        assertFalse(TurretTracker.updateLockedState(true, 2.6, 1.5, 2.5));

        // Vision-loss grace hold prevents instant Limelight <-> Pinpoint bounce
        assertTrue(TurretTracker.isWithinVisionGracePeriod(1200L, 1000L, 300L));
        assertFalse(TurretTracker.isWithinVisionGracePeriod(1350L, 1000L, 300L));
        assertFalse(TurretTracker.isWithinVisionGracePeriod(1000L, 0L, 300L));

        // Velocity damping + additive kS:
        // CW error (+10 deg) with kP=0.02, kD=0.0015, kS=0.04:
        //   undamped: 0.02*10 + 0.04 = 0.24
        //   damped at -40 deg/s CW: (0.02*10 + 0.0015*(-40)) + 0.04 = 0.14 + 0.04 = 0.18
        double undamped = TurretTracker.computeTurretPowerWithVelocity(
                10.0, 0.0, 0.20, 0.05, 0.020, 0.0015, 1.5, 2.5, false, 0.04, 0.55, 5.0, false);
        double damped = TurretTracker.computeTurretPowerWithVelocity(
                10.0, -40.0, 0.20, 0.05, 0.020, 0.0015, 1.5, 2.5, false, 0.04, 0.55, 5.0, false);
        assertEquals(0.24, undamped, 1e-6);
        assertEquals(0.18, damped, 1e-6);

        // When already locked and within unlockDeadband (2.5 deg), power stays exactly 0.0
        double heldZero = TurretTracker.computeTurretPowerWithVelocity(
                2.0, 0.0, 0.0, 0.02, 0.020, 0.0015, 1.5, 2.5, true, 0.04, 0.55, 2.5, false);
        assertEquals(0.0, heldZero, 1e-6);

        // Soft limit respects invertDirection flag
        assertEquals(0.0, TurretTracker.applySoftLimit(-0.4, -170.0, 170.0, true), 1e-6);
        assertEquals(0.4, TurretTracker.applySoftLimit(0.4, -170.0, 170.0, true), 1e-6);
        assertEquals(0.0, TurretTracker.applySoftLimit(0.4, 170.0, 170.0, true), 1e-6);
        assertEquals(-0.4, TurretTracker.applySoftLimit(-0.4, 170.0, 170.0, true), 1e-6);

        // Complementary synthesis: shortest-arc angle blending across ±180° wraparound
        assertEquals(180.0, TurretTracker.blendAnglesDeg(175.0, -175.0, 0.5), 1e-6);
        assertEquals(18.0, TurretTracker.blendAnglesDeg(20.0, 10.0, 0.8), 1e-6);

        // Equal 50/50 Limelight + Pinpoint average prevents sensors from arguing or jittering on weight shifts
        assertEquals(0.50, TurretTracker.DEFAULT_VISION_WEIGHT_STEADY, 1e-6);
        assertEquals(0.50, TurretTracker.DEFAULT_VISION_WEIGHT_MOVING, 1e-6);
        assertEquals(15.0, TurretTracker.blendAnglesDeg(20.0, 10.0, 0.50), 1e-6);

        // Motion-adaptive vision weight shifts cleanly when steady != moving
        assertEquals(0.85, TurretTracker.computeAdaptiveVisionWeight(0.0, 0.85, 0.55, 90.0), 1e-6);
        assertEquals(0.70, TurretTracker.computeAdaptiveVisionWeight(45.0, 0.85, 0.55, 90.0), 1e-6);
        assertEquals(0.55, TurretTracker.computeAdaptiveVisionWeight(120.0, 0.85, 0.55, 90.0), 1e-6);

        // Steady-state gating prevents camera-lag bias corruption during fast motion
        assertTrue(TurretTracker.isSteadyForBiasCalibration(5.0, 10.0));
        assertFalse(TurretTracker.isSteadyForBiasCalibration(40.0, 0.0));
        assertFalse(TurretTracker.isSteadyForBiasCalibration(0.0, 50.0));

        // Hardware-verified normal motor polarity: +power = CW (right), -power = CCW (left);
        // Limelight upside-down sign is handled at sensor level (LimelightVision.DEFAULT_INVERT_TX = true).
        assertFalse(TurretTracker.DEFAULT_INVERT_TURRET_DIRECTION);
        double turnLeftPower = TurretTracker.computeTurretPowerWithVelocity(
                -15.0, 0.0, 0.0, 0.1, TurretTracker.DEFAULT_KP, TurretTracker.DEFAULT_KD,
                TurretTracker.DEFAULT_DEADBAND_DEG, TurretTracker.DEFAULT_UNLOCK_DEADBAND_DEG, false,
                TurretTracker.DEFAULT_KS, TurretTracker.DEFAULT_MAX_POWER, 10.0,
                TurretTracker.DEFAULT_INVERT_TURRET_DIRECTION);
        double turnRightPower = TurretTracker.computeTurretPowerWithVelocity(
                15.0, 0.0, 0.0, 0.1, TurretTracker.DEFAULT_KP, TurretTracker.DEFAULT_KD,
                TurretTracker.DEFAULT_DEADBAND_DEG, TurretTracker.DEFAULT_UNLOCK_DEADBAND_DEG, false,
                TurretTracker.DEFAULT_KS, TurretTracker.DEFAULT_MAX_POWER, 10.0,
                TurretTracker.DEFAULT_INVERT_TURRET_DIRECTION);
        assertTrue(turnLeftPower < 0.0);   // -power turns CCW/left
        assertTrue(turnRightPower > 0.0);  // +power turns CW/right

        // Velocity damping smoothly reduces power to 0 without reverse-kick stalling on ADC noise
        double dampedToZero = TurretTracker.computeTurretPowerWithVelocity(
                4.0, -80.0, 0.0, 0.1, 0.020, 0.0012, 1.5, 2.5, false, 0.06, 0.60, 10.0, false);
        // pTerm=+0.08, dTerm=-0.096 -> clamped cleanly to 0.0 (no reverse stall!)
        assertEquals(0.0, dampedToZero, 1e-6);

        // Last-frame edge-exit recovery leads toward exit edge and clamps strictly inside ±90°
        assertEquals(-32.0, TurretTracker.computeLastFrameRecoveryAngleDeg(-20.0, 15.0, 90.0), 1e-6);
        assertEquals(32.0, TurretTracker.computeLastFrameRecoveryAngleDeg(20.0, -15.0, 90.0), 1e-6);
        assertEquals(90.0, TurretTracker.computeLastFrameRecoveryAngleDeg(85.0, -15.0, 90.0), 1e-6);
        assertEquals(15.0, TurretTracker.computeLastFrameRecoveryAngleDeg(15.0, 2.0, 90.0), 1e-6);

        // Driver chassis-turn feedforward counter-rotates immediately at 0ms latency:
        // Robot turns LEFT (turnInput=+1.0) -> turret turns RIGHT (+power with normal motor polarity)
        assertEquals(0.30, TurretTracker.computeDriverTurnFeedforwardPower(1.0, 0.30, false), 1e-6);
        assertEquals(-0.30, TurretTracker.computeDriverTurnFeedforwardPower(-1.0, 0.30, false), 1e-6);
        assertEquals(0.0, TurretTracker.computeDriverTurnFeedforwardPower(0.02, 0.30, false), 1e-6);

        // Wire-wrap total range capped at 360° (±175° soft = 350°, ±180° hard cutoff = 360° max)
        assertEquals(175.0, TurretTracker.DEFAULT_TURRET_LIMIT_DEG, 1e-6);
        assertEquals(180.0, TurretTracker.DEFAULT_TURRET_HARD_CUTOFF_DEG, 1e-6);
        assertTrue(TurretTracker.DEFAULT_TURRET_LIMIT_DEG * 2.0 < 360.0);
        assertEquals(360.0, TurretTracker.DEFAULT_TURRET_HARD_CUTOFF_DEG * 2.0, 1e-6);
        assertTrue(new TurretTracker(null, null, null).isPinpointFallbackEnabled());
    }
}
