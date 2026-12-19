package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

public class HiveResetTest {
    @Test public void recoversWholeTurnsAcrossWrapsInBothEncoderDirections() {
        for (double direction : new double[]{1, -1}) {
            for (int angle = -174; angle <= 174; angle++) {
                double raw = (250 + direction * angle * 2.75 + 720) % 360;
                for (int missed = -2; missed <= 2; missed++) {
                    double zero = 250 + 360 * missed;
                    assertEquals(angle, TurretAngleController.resolveRecoveryAngle(
                            raw, zero, direction, angle, 0), 1e-6);
                }
            }
        }
    }

    @Test public void clockwiseCameraOffsetAddsToBearingAndPreservesEncoderPrecision() {
        // HIVE at +30, camera sees it 14 degrees right. Encoder measures +45.
        assertEquals(45, TurretAngleController.resolveRecoveryAngle(
                13.75, 250, 1, 30, 14), 1e-6);
    }

    @Test public void refusesPoorAgreementInvalidReadingsAndTravelBeyondLimits() {
        assertTrue(Double.isNaN(TurretAngleController.resolveRecoveryAngle(0, 0, 1, 65, 0)));
        assertTrue(Double.isNaN(TurretAngleController.resolveRecoveryAngle(0, 0, 1, 0, Double.NaN)));
        assertTrue(Double.isNaN(TurretAngleController.resolveRecoveryAngle(0, 0, 1, -16, 16)));
        assertTrue(Double.isNaN(TurretAngleController.resolveRecoveryAngle(124, 0, 1, 174, 0)));
        assertTrue(Double.isNaN(TurretAngleController.resolveRecoveryAngle(0, 0, 1, 170, 10)));
    }

    @Test public void requiresSettlingAndDistinctConsistentFramesAfterMotionOrLoss() {
        HiveResetCheck check = new HiveResetCheck();
        assertFalse(check.settled(true, 1000));
        assertTrue(check.settled(true, 1250));
        assertFalse(check.confirm(45, 999));
        assertFalse(check.confirm(45, 1200));
        assertFalse(check.confirm(45, 1200));
        assertFalse(check.confirm(50, 1220));
        assertTrue(check.confirm(50.2, 1240));
        assertFalse(check.confirm(Double.NaN, 1250));
        assertFalse(check.confirm(50, 1260));
        assertFalse(check.settled(false, 1270));
        assertFalse(check.settled(true, 1300));
        assertTrue(check.settled(true, 1550));
        assertFalse(check.confirm(50, 1530));
        assertTrue(check.confirm(50, 1540));
    }
}
