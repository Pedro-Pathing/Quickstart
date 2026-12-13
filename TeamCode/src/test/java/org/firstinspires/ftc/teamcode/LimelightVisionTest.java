package org.firstinspires.ftc.teamcode;

import org.junit.Test;

import static org.junit.Assert.*;

/**
 * JVM JUnit 4 unit tests for {@link LimelightVision} pure math, angle conventions,
 * pipeline/tag configuration, and null-hardware safety.
 */
public class LimelightVisionTest {

    @Test
    public void testBearingFromCameraSpaceAndFallback() {
        // Tag 1m right, 1m forward -> +45 deg (CW/right)
        assertEquals(45.0, LimelightVision.computeBearingFromCameraSpace(1.0, 1.0, 0.0), 1e-6);

        // Tag 1m left, 1m forward -> -45 deg (CCW/left)
        assertEquals(-45.0, LimelightVision.computeBearingFromCameraSpace(-1.0, 1.0, 0.0), 1e-6);

        // Tag dead ahead -> 0 deg (ignores 2D fallback)
        assertEquals(0.0, LimelightVision.computeBearingFromCameraSpace(0.0, 2.0, 15.0), 1e-6);

        // Missing/too-close 3D depth (<= 0.05m) falls back to 2D tx
        assertEquals(-12.5, LimelightVision.computeBearingFromCameraSpace(0.0, 0.0, -12.5), 1e-6);
        assertEquals(8.0, LimelightVision.computeBearingFromCameraSpace(0.5, 0.05, 8.0), 1e-6);

        // 2D horizontal alignment ignores vertical axis (tx for landscape, ty if sideways 90°, optional sign invert)
        assertEquals(-14.0, LimelightVision.selectHorizontalOffsetDeg(-14.0, 22.0, false), 1e-6);
        assertEquals(22.0, LimelightVision.selectHorizontalOffsetDeg(-14.0, 22.0, true), 1e-6);
        assertEquals(14.0, LimelightVision.selectHorizontalOffsetDeg(-14.0, 22.0, false, true), 1e-6);
        assertTrue(LimelightVision.DEFAULT_INVERT_TX);

        // Multi-AprilTag coordinate averaging
        assertEquals(0.0, LimelightVision.averageCoordinates(-10.0, 10.0), 1e-6);
        assertEquals(5.0, LimelightVision.averageCoordinates(2.0, 5.0, 8.0), 1e-6);
        assertEquals(0.0, LimelightVision.averageCoordinates(), 1e-6);
    }

    @Test
    public void testTurretTurnAngleWithStaticOffset() {
        assertEquals(10.0, LimelightVision.computeTurretTurnAngleDeg(12.0, 2.0), 1e-6);
        assertEquals(-7.0, LimelightVision.computeTurretTurnAngleDeg(-5.0, 2.0), 1e-6);
        assertEquals(15.0, LimelightVision.computeTurretTurnAngleDeg(12.0, -3.0), 1e-6);
        assertEquals(0.0, LimelightVision.computeTurretTurnAngleDeg(0.0, 0.0), 1e-6);
    }

    @Test
    public void testHiveAngleRelRobotDeg() {
        // Turret centered (0 deg): tag +15 deg right (CW) -> hive is at -15 deg (CW) w.r.t. robot
        assertEquals(-15.0, LimelightVision.computeHiveAngleRelRobotDeg(0.0, 15.0), 1e-6);

        // Turret centered (0 deg): tag -20 deg left (CCW) -> hive is at +20 deg (CCW) w.r.t. robot
        assertEquals(20.0, LimelightVision.computeHiveAngleRelRobotDeg(0.0, -20.0), 1e-6);

        // Turret rotated +30 deg CCW (left), tag +10 deg right (CW) -> hive is at +20 deg CCW w.r.t. robot
        assertEquals(20.0, LimelightVision.computeHiveAngleRelRobotDeg(30.0, 10.0), 1e-6);

        // Turret rotated -45 deg CW (right), tag -15 deg left (CCW) -> hive is at -30 deg CW w.r.t. robot
        assertEquals(-30.0, LimelightVision.computeHiveAngleRelRobotDeg(-45.0, -15.0), 1e-6);

        // Wraparound across +180 / -180 boundary
        // Turret at +170 deg CCW, tag -20 deg left -> +190 deg normalizes to -170 deg
        assertEquals(-170.0, LimelightVision.computeHiveAngleRelRobotDeg(170.0, -20.0), 1e-6);

        // Turret at -170 deg CW, tag +20 deg right -> -190 deg normalizes to +170 deg
        assertEquals(170.0, LimelightVision.computeHiveAngleRelRobotDeg(-170.0, 20.0), 1e-6);

        // NaN turret angle or NaN turn angle safely propagates NaN
        assertTrue(Double.isNaN(LimelightVision.computeHiveAngleRelRobotDeg(Double.NaN, 10.0)));
        assertTrue(Double.isNaN(LimelightVision.computeHiveAngleRelRobotDeg(10.0, Double.NaN)));
    }

    @Test
    public void testNormalizeAngleDeg() {
        assertEquals(0.0, LimelightVision.normalizeAngleDeg(0.0), 1e-6);
        assertEquals(180.0, LimelightVision.normalizeAngleDeg(180.0), 1e-6);
        assertEquals(180.0, LimelightVision.normalizeAngleDeg(-180.0), 1e-6);
        assertEquals(-170.0, LimelightVision.normalizeAngleDeg(190.0), 1e-6);
        assertEquals(170.0, LimelightVision.normalizeAngleDeg(-190.0), 1e-6);
        assertEquals(0.0, LimelightVision.normalizeAngleDeg(360.0), 1e-6);
        assertEquals(0.0, LimelightVision.normalizeAngleDeg(-360.0), 1e-6);
    }

    @Test
    public void testNullHardwareSafeUpdateAndConfig() {
        LimelightVision vision = new LimelightVision((com.qualcomm.hardware.limelightvision.Limelight3A) null);
        assertFalse(vision.isConnected());

        // Default Red Hive config: Pipeline 0, accepts any tag configured on that pipeline
        assertEquals(Robot.PIPELINE_ID_RED, vision.getPipelineIndex());
        assertEquals(LimelightVision.ANY_TAG_ID, vision.getTargetTagId());

        // Switch to Blue Hive config: Pipeline 2, optional tag filter
        vision.configureTarget(Robot.PIPELINE_ID_BLUE, LimelightVision.ANY_TAG_ID);
        assertEquals(2, vision.getPipelineIndex());
        assertEquals(LimelightVision.ANY_TAG_ID, vision.getTargetTagId());

        // Static offset adjustment
        vision.setStaticOffsetDeg(1.5);
        vision.adjustStaticOffsetDeg(-0.5);
        assertEquals(1.0, vision.getStaticOffsetDeg(), 1e-6);

        // Safe update without hardware
        vision.start();
        LimelightVision.AprilTagReading reading = vision.update(0.0);
        assertNotNull(reading);
        assertFalse(reading.resultValid);
        assertFalse(reading.targetVisible);
        assertEquals(-1, reading.tagId);
        assertEquals(0.0, reading.turretTurnAngleDeg, 1e-6);
        assertTrue(Double.isNaN(reading.hiveAngleRelRobotDeg));
        vision.addTelemetry(null);
        vision.stop();
    }

    @Test
    public void testTelemetryAngleFormatting() {
        assertEquals("--", LimelightVision.formatAngleDeg(Double.NaN));
        assertEquals("--", LimelightVision.formatAngleDeg(Double.POSITIVE_INFINITY));
        assertEquals("12.35°", LimelightVision.formatAngleDeg(12.346));
        assertEquals("-45.00°", LimelightVision.formatAngleDeg(-45.0));
    }
}
