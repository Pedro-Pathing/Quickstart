package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;
import org.junit.Test;

import static org.junit.Assert.*;

/** Unit tests for the turret tracker math and state helpers. */
public class TurretTrackerLogicTest {

    @Test
    public void forwardResetDiscardsTurnCountAndTracksAcrossEncoderWrap() {
        TurretAngleController motor = new TurretAngleController(null, null);
        for (double degrees : new double[]{0, 120, 240, 350, 350}) {
            motor.updateSample(degrees / 360 * 3.3, 3.3, 0.02);
        }
        assertTrue(Math.abs(motor.angle()) > 120);
        assertTrue(motor.requestReturnToZero());
        assertTrue(motor.resetForwardForSession());
        assertTrue(motor.isCalibrated());
        assertFalse(motor.isReturningToZero());
        assertEquals(0, motor.angle(), 1e-6);
        assertEquals(0, motor.velocity(), 1e-6);
        motor.updateSample(17.5 / 360 * 3.3, 3.3, 0.02);
        assertEquals(-10, motor.angle(), 1e-6);
    }

    @Test
    public void forwardResetRequiresValidEncoderSample() {
        TurretAngleController motor = new TurretAngleController(null, null);
        assertFalse(motor.resetForwardForSession());
        motor.updateSample(Double.NaN, 3.3, 0.02);
        assertFalse(motor.resetForwardForSession());
        assertFalse(motor.isCalibrated());
    }

    @Test
    public void zeroOrMissingPoseCannotEnableFieldTracking() {
        assertFalse(PinpointHiveTracker.hasFieldPose(null));
        assertFalse(PinpointHiveTracker.hasFieldPose(new Pose(0.0, 0.0, 0.0)));
        assertFalse(PinpointHiveTracker.hasFieldPose(new Pose(0.0, 0.0, 2.0 * Math.PI)));
        assertFalse(PinpointHiveTracker.hasFieldPose(new Pose(Double.NaN, 8.0, 0.0)));
        assertTrue(PinpointHiveTracker.hasFieldPose(new Pose(56.0, 8.0, Math.PI / 2.0)));
    }

    @Test
    public void closestHiveSelectsThePipelineForTheSameAlliance() {
        // Red hives: RED_LOW (56, 54), RED_HIGH (57, 92). Blue: BLUE_LOW (84, 51), BLUE_HIGH (85, 87).
        assertEquals(Robot.PIPELINE_ID_RED, HiveFieldMap.select(false, 60.0, 12.0).pipeline);
        assertEquals(Robot.PIPELINE_ID_RED_2, HiveFieldMap.select(false, 60.0, 132.0).pipeline);
        assertEquals(Robot.PIPELINE_ID_BLUE, HiveFieldMap.select(true, 60.0, 12.0).pipeline);
        assertEquals(Robot.PIPELINE_ID_BLUE_2, HiveFieldMap.select(true, 60.0, 132.0).pipeline);
    }

    @Test
    public void fenceZonesCoverOneAndAHalfTilesOnBothSides() {
        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 30, 0), false));
        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 114, 0), false));
        assertFalse(HiveFieldMap.inShootingZone(new Pose(72, 72, 0), true));

        // New entry is inset by 2 in. Exit uses the full 36 in depth.
        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 34, 0), false));
        assertFalse(HiveFieldMap.inShootingZone(new Pose(72, 35, 0), false));
        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 36, 0), true));
        assertFalse(HiveFieldMap.inShootingZone(new Pose(72, 36.1, 0), true));

        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 110, 0), false));
        assertFalse(HiveFieldMap.inShootingZone(new Pose(72, 109, 0), false));
        assertTrue(HiveFieldMap.inShootingZone(new Pose(72, 108, 0), true));
        assertFalse(HiveFieldMap.inShootingZone(new Pose(72, 107.9, 0), true));
    }

    @Test
    public void approachSelectsTheHiveForTheProjectedFenceZone() {
        // Velocity is field-relative even when the chassis is facing along the fence.
        Pose lowApproach = new Pose(72.0, 45.0, 0.0);
        Pose highApproach = new Pose(72.0, 99.0, Math.PI);
        // Projected entry (72, 33) is closer to RED_LOW (56, 54) than RED_HIGH (57, 92).
        assertSame(HiveFieldMap.Hive.RED_LOW, HiveFieldMap.approachedHive(
                lowApproach, new Velocity(0.0, -30.0, 0.0), false));
        assertSame(HiveFieldMap.Hive.BLUE_HIGH, HiveFieldMap.approachedHive(
                highApproach, new Velocity(0.0, 30.0, 0.0), true));
    }

    @Test
    public void approachRequiresMotionIntoTheZoneWithinTheLookahead() {
        Pose pose = new Pose(72.0, 45.0, 0.0);
        assertNull(HiveFieldMap.approachedHive(pose, null, false));
        assertNull(HiveFieldMap.approachedHive(pose, new Velocity(0, Double.NaN, 0), false));
        assertNull(HiveFieldMap.approachedHive(pose, Velocity.zero(), false));
        assertNull(HiveFieldMap.approachedHive(pose, new Velocity(30.0, 0.0, 0.0), false));
        assertNull(HiveFieldMap.approachedHive(pose, new Velocity(0.0, 30.0, 0.0), false));
        assertNull(HiveFieldMap.approachedHive(pose, new Velocity(0.0, -25.0, 0.0), false));
    }

    @Test
    public void testSoftLimitProtection() {
        // At -170 deg, positive power (clockwise, further negative) is blocked; negative power allowed
        assertEquals(0.0, TurretAngleController.applySoftLimit(0.4, -170.0, 170.0, false), 1e-6);
        assertEquals(-0.4, TurretAngleController.applySoftLimit(-0.4, -170.0, 170.0, false), 1e-6);

        // At +170 deg, negative power (CCW, further positive) is blocked; positive power allowed
        assertEquals(0.0, TurretAngleController.applySoftLimit(-0.4, 170.0, 170.0, false), 1e-6);
        assertEquals(0.4, TurretAngleController.applySoftLimit(0.4, 170.0, 170.0, false), 1e-6);

        // NaN angle (no encoder attached) passes power through unchanged
        assertEquals(0.4, TurretAngleController.applySoftLimit(0.4, Double.NaN, 170.0, false), 1e-6);
    }

    @Test
    public void testMelonBoticsEncoderUnwrapAndTurretAngle() {
        // 1.65 V out of 3.3 V -> 180 deg
        assertEquals(180.0, TurretAngleController.computeEncoderDegreesFromVoltage(1.65, 3.3), 1e-6);
        assertEquals(0.0, TurretAngleController.computeEncoderDegreesFromVoltage(0.0, 3.3), 1e-6);
        assertEquals(360.0, TurretAngleController.computeEncoderDegreesFromVoltage(3.3, 3.3), 1e-6);

        // Wraparound across 355° -> 5° is +10°, and 5° -> 355° is -10°
        assertEquals(10.0, TurretAngleController.unwrapEncoderDeltaDeg(5.0, 355.0), 1e-6);
        assertEquals(-10.0, TurretAngleController.unwrapEncoderDeltaDeg(355.0, 5.0), 1e-6);

        // 275 deg of encoder travel at 2.75:1 gear ratio = 100 deg of turret travel
        assertEquals(100.0, TurretAngleController.computeTurretAngleDeg(375.0, 100.0, 1.0, 2.75), 1e-6);
        assertEquals(-100.0, TurretAngleController.computeTurretAngleDeg(375.0, 100.0, -1.0, 2.75), 1e-6);
    }

    @Test
    public void testAutonomousHandoffResolvesTurretEncoderRevolution() {
        // Last autonomous angle was +175°. The turret moved a further degree before TeleOp read it.
        double zero = TurretAngleController.resolveZeroEncoderAngle(114.0, 350.0, 1.0, 175.0);
        assertEquals(176.0, TurretAngleController.computeTurretAngleDeg(114.0, zero, 1.0, 2.75), 1e-6);

        // The tracker uses the opposite sign to the autonomous angle and saved encoder direction.
        double trackerZero = TurretAngleController.resolveZeroEncoderAngle(114.0, 350.0, -1.0, -175.0);
        double trackerAngle = TurretAngleController.computeTurretAngleDeg(114.0, trackerZero, -1.0, 2.75);
        assertEquals(-176.0, trackerAngle, 1e-6);
        // Positive power would move farther clockwise, so only negative recovery power is allowed.
        assertEquals(0.0, TurretAngleController.applySoftLimit(
                0.4, trackerAngle, TurretAngleController.SOFT_LIMIT_DEG, false), 1e-6);
        assertEquals(-0.4, TurretAngleController.applySoftLimit(
                -0.4, trackerAngle, TurretAngleController.SOFT_LIMIT_DEG, false), 1e-6);

        // Standalone startup still resolves the nearest revolution to forward.
        double standalone = TurretAngleController.resolveZeroEncoderAngle(17.5, 350.0, 1.0, Double.NaN);
        assertEquals(10.0, TurretAngleController.computeTurretAngleDeg(17.5, standalone, 1.0, 2.75), 1e-6);
    }

    @Test
    public void testAprilTagRelativeBearingAndAimError() {
        // Tag 1m right, 1m forward -> +45 deg bearing
        assertEquals(45.0, LimelightVision.computeBearingFromCameraSpace(1.0, 1.0, 0.0), 1e-6);

        // Tag 1m left, 1m forward -> -45 deg bearing
        assertEquals(-45.0, LimelightVision.computeBearingFromCameraSpace(-1.0, 1.0, 0.0), 1e-6);

        // Tag dead ahead -> 0 deg
        assertEquals(0.0, LimelightVision.computeBearingFromCameraSpace(0.0, 2.0, 99.0), 1e-6);

        // Invalid/zero depth falls back to 2D tx
        assertEquals(12.5, LimelightVision.computeBearingFromCameraSpace(0.0, 0.0, 12.5), 1e-6);

        // Aim error applies static trim offset
        assertEquals(10.0, LimelightVision.computeTurretTurnAngleDeg(12.0, 2.0), 1e-6);
        assertEquals(-7.0, LimelightVision.computeTurretTurnAngleDeg(-5.0, 2.0), 1e-6);
    }

    @Test
    public void testReturnToZeroSafelyCancelsWithoutEncoder() {
        TurretAngleController motor = new TurretAngleController(null, null);
        assertFalse(motor.hasAngle());
        assertFalse(motor.requestReturnToZero());
        assertFalse(motor.isReturningToZero());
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
        assertEquals(Shooter.TELEOP_RPM, TurretTracker.computeDistanceAdjustedRpm(72.0));
        assertEquals(Shooter.TELEOP_RPM + 50, TurretTracker.computeDistanceAdjustedRpm(92.0));
        assertEquals(Shooter.TELEOP_RPM - 50, TurretTracker.computeDistanceAdjustedRpm(52.0));
        assertEquals(1400, TurretTracker.computeDistanceAdjustedRpm(10.0));
        assertEquals(1650, TurretTracker.computeDistanceAdjustedRpm(200.0));
    }

    @Test
    public void testPinpointHiveAngleAndDistance() {
        // Robot at (57, 8) facing +Y (90 deg), Red Hive at (57, 118) -> straight ahead (0 deg), dist 110 in
        assertEquals(0.0,
                PinpointHiveTracker.bearingDeg(57.0, 8.0, 90.0, 57.0, 118.0), 1e-6);
        assertEquals(110.0,
                PinpointHiveTracker.distanceInches(57.0, 8.0, 57.0, 118.0), 1e-6);

        // Robot at (0, 0) facing +X (0 deg), hive at (10, 10) -> +45 deg CCW (left)
        assertEquals(45.0,
                PinpointHiveTracker.bearingDeg(0.0, 0.0, 0.0, 10.0, 10.0), 1e-6);

        // Robot at (0, 0) facing +Y (90 deg), hive at (10, 10) -> -45 deg CW (right)
        assertEquals(-45.0,
                PinpointHiveTracker.bearingDeg(0.0, 0.0, 90.0, 10.0, 10.0), 1e-6);

        // NaN safety
        assertTrue(Double.isNaN(
                PinpointHiveTracker.bearingDeg(Double.NaN, 0.0, 0.0, 57.0, 118.0)));
    }

    @Test
    public void testAimPowerDampingSlewAndInversion() {
        // At 10° error the default gains request 0.195. Motion toward the target reduces it.
        assertEquals(0.195, TurretAngleController.computeAimPower(
                10.0, 0.0, 0.20, 0.05, 1.5, 0.55, 5.0, false), 1e-6);
        assertEquals(0.115, TurretAngleController.computeAimPower(
                10.0, -40.0, 0.20, 0.05, 1.5, 0.55, 5.0, false), 1e-6);
        assertEquals(0.0, TurretAngleController.computeAimPower(
                2.0, 0.0, 0.0, 0.02, 2.5, 0.55, 2.5, false), 1e-6);
        assertEquals(0.0, TurretAngleController.computeAimPower(
                4.0, -80.0, 0.0, 0.1, 1.5, 0.60, 10.0, false), 1e-6);
        assertEquals(0.025, TurretAngleController.computeAimPower(
                30.0, 0.0, 0.0, 0.02, 1.0, 0.30, 1.25, false), 1e-6);
        assertEquals(-0.195, TurretAngleController.computeAimPower(
                10.0, 0.0, 0.0, 0.05, 1.5, 0.55, 5.0, true), 1e-6);
    }

    @Test
    public void fineAimImmediatelyEnforcesItsPowerCapAfterCoarseAim() {
        assertEquals(0.18, TurretAngleController.computeAimPower(
                10.0, 0.0, 0.45, 0.02, 1.0, 0.18, 1.25, false), 1e-6);
        assertEquals(-0.18, TurretAngleController.computeAimPower(
                -10.0, 0.0, -0.45, 0.02, 1.0, 0.18, 1.25, false), 1e-6);
    }

    @Test
    public void testInvertedSoftLimitsAndCableTravel() {
        assertEquals(0.0, TurretAngleController.applySoftLimit(-0.4, -170.0, 170.0, true), 1e-6);
        assertEquals(0.4, TurretAngleController.applySoftLimit(0.4, -170.0, 170.0, true), 1e-6);
        assertEquals(0.0, TurretAngleController.applySoftLimit(0.4, 170.0, 170.0, true), 1e-6);
        assertEquals(-0.4, TurretAngleController.applySoftLimit(-0.4, 170.0, 170.0, true), 1e-6);
        assertEquals(175.0, TurretAngleController.SOFT_LIMIT_DEG, 1e-6);
        assertEquals(180.0, TurretAngleController.HARD_LIMIT_DEG, 1e-6);
    }

    @Test
    public void testDiagnosticBlendingAndRecovery() {
        assertEquals(180.0, DiagnosticTurretTracker.blendAngles(175.0, -175.0, 0.5), 1e-6);
        assertEquals(15.0, DiagnosticTurretTracker.blendAngles(20.0, 10.0, 0.5), 1e-6);
        assertEquals(0.08, DiagnosticTurretTracker.headingFeedforward(100.0, false), 1e-6);
        assertEquals(-0.08, DiagnosticTurretTracker.headingFeedforward(100.0, true), 1e-6);
        assertEquals(-32.0, DiagnosticTurretTracker.recoveryAngle(-20.0, 15.0), 1e-6);
        assertEquals(32.0, DiagnosticTurretTracker.recoveryAngle(20.0, -15.0), 1e-6);
        assertEquals(175.0, DiagnosticTurretTracker.recoveryAngle(170.0, -15.0), 1e-6);
        assertEquals(15.0, DiagnosticTurretTracker.recoveryAngle(15.0, 2.0), 1e-6);
    }
}
