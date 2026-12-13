package org.firstinspires.ftc.teamcode;

import org.junit.Test;
import static org.junit.Assert.*;

import java.util.List;

public class DiagnosticLogicTest {

    @Test
    public void testDiagnosticModesEnum() {
        // Verify all 9 modes exist (MENU + 8 guided component/tuner modes)
        DiagnosticTest.Mode[] modes = DiagnosticTest.Mode.values();
        assertEquals(9, modes.length);
        assertEquals("[0] COMPONENT MENU", DiagnosticTest.Mode.MENU.label);
        assertEquals("[1] DRIVETRAIN", DiagnosticTest.Mode.DRIVETRAIN.label);
        assertEquals("[2] SHOOTER (RPM + PIDF)", DiagnosticTest.Mode.SHOOTER.label);
        assertEquals("[3] INTAKE", DiagnosticTest.Mode.INTAKE.label);
        assertEquals("[4] TURRET (ENC + LL)", DiagnosticTest.Mode.TURRET.label);
        assertEquals("[5] GATE", DiagnosticTest.Mode.GATE.label);
        assertEquals("[6] FLOWER ARM", DiagnosticTest.Mode.FLOWER_ARM.label);
        assertEquals("[7] LIMELIGHT LUT", DiagnosticTest.Mode.LIMELIGHT_LUT.label);
        assertEquals("[8] FULL TELEOP", DiagnosticTest.Mode.TELEOP.label);
    }

    @Test
    public void testDiagnosticTunerHelpersAndIntakeTuning() {
        // Servo position clamping & rounding
        assertEquals(0.52, DiagnosticTest.clampServoPos(0.50 + 0.02), 1e-6);
        assertEquals(1.0, DiagnosticTest.clampServoPos(1.25), 1e-6);
        assertEquals(0.0, DiagnosticTest.clampServoPos(-0.10), 1e-6);

        // Generic stepValue clamping
        assertEquals(1475.0, DiagnosticTest.stepValue(1450.0, 25.0, 0.0, 2600.0), 1e-6);
        assertEquals(0.0, DiagnosticTest.stepValue(10.0, -25.0, 0.0, 2600.0), 1e-6);
        assertEquals(1.0, DiagnosticTest.stepValue(0.98, 0.05, 0.05, 1.0), 1e-6);

        // Menu cursor wrapping
        assertEquals(7, DiagnosticTest.wrapIndex(0, -1, 8));
        assertEquals(0, DiagnosticTest.wrapIndex(7, 1, 8));
        assertEquals(3, DiagnosticTest.wrapIndex(2, 1, 8));

        // Intake live-tunable powers (null-safe)
        Intake intake = new Intake(null);
        intake.setIntakePower(0.85);
        intake.setShootingPower(0.60);
        assertEquals(0.85, intake.getIntakePower(), 1e-6);
        assertEquals(0.60, intake.getShootingPower(), 1e-6);
        intake.startIntake();
        assertEquals(0.85, intake.getPower(), 1e-6);
        intake.shootArtifacts();
        assertEquals(0.60, intake.getPower(), 1e-6);
        intake.intakeStop();
        assertEquals(0.0, intake.getPower(), 1e-6);
    }

    @Test
    public void testCargoTrackerQueueLogic() {
        VoltageCargoTracker tracker = new VoltageCargoTracker();

        // Initially empty
        assertEquals(0, tracker.getCount());
        assertTrue(tracker.isEmpty());
        assertFalse(tracker.isFull());

        // Add 4 items up to capacity
        assertTrue(tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN));
        assertEquals(1, tracker.getCount());
        assertEquals(1, tracker.getPollenCount());
        assertEquals(0, tracker.getNectarCount());

        assertTrue(tracker.addCargo(VoltageCargoTracker.CargoType.NECTAR));
        assertEquals(2, tracker.getCount());
        assertEquals(1, tracker.getPollenCount());
        assertEquals(1, tracker.getNectarCount());

        assertTrue(tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN));
        assertTrue(tracker.addCargo(VoltageCargoTracker.CargoType.NECTAR));

        // Now full (4/4)
        assertEquals(4, tracker.getCount());
        assertTrue(tracker.isFull());
        assertEquals(2, tracker.getPollenCount());
        assertEquals(2, tracker.getNectarCount());

        // 5th item should be rejected (capacity capped at 4)
        assertFalse(tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN));
        assertEquals(4, tracker.getCount());

        // Verify FIFO order: 1st in was POLLEN
        VoltageCargoTracker.CargoType popped1 = tracker.popShooterCargo();
        assertEquals(VoltageCargoTracker.CargoType.POLLEN, popped1);
        assertEquals(3, tracker.getCount());

        // 2nd in was NECTAR
        VoltageCargoTracker.CargoType popped2 = tracker.popShooterCargo();
        assertEquals(VoltageCargoTracker.CargoType.NECTAR, popped2);
        assertEquals(2, tracker.getCount());

        // Test clear
        tracker.clear();
        assertEquals(0, tracker.getCount());
        assertTrue(tracker.isEmpty());
    }

    @Test
    public void testCargoTrackerPopEmptyReturnsNull() {
        VoltageCargoTracker tracker = new VoltageCargoTracker();
        assertNull(tracker.popShooterCargo());
        assertNull(tracker.popEjectCargo());
    }

    @Test
    public void testCargoTrackerReverseEject() {
        VoltageCargoTracker tracker = new VoltageCargoTracker();
        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);
        tracker.addCargo(VoltageCargoTracker.CargoType.NECTAR);

        // popEjectCargo pops from the back (LIFO for intake ejection)
        VoltageCargoTracker.CargoType ejected = tracker.popEjectCargo();
        assertEquals(VoltageCargoTracker.CargoType.NECTAR, ejected);
        assertEquals(1, tracker.getCount());
    }

    @Test
    public void testCargoListCopySafety() {
        VoltageCargoTracker tracker = new VoltageCargoTracker();
        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);

        List<VoltageCargoTracker.CargoType> list = tracker.getCargoList();
        assertEquals(1, list.size());
        list.clear(); // mutating the returned list should not affect the internal queue

        assertEquals(1, tracker.getCount());
    }

    @Test
    public void testCargoFullCapacityAlert() {
        VoltageCargoTracker tracker = new VoltageCargoTracker();
        assertFalse(tracker.checkAndClearFullCapacityAlert());

        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);
        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);
        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);
        assertFalse(tracker.checkAndClearFullCapacityAlert());

        // Adding 4th ball hits capacity
        tracker.addCargo(VoltageCargoTracker.CargoType.POLLEN);
        assertTrue(tracker.checkAndClearFullCapacityAlert());

        // Subsequent check returns false (cleared)
        assertFalse(tracker.checkAndClearFullCapacityAlert());
    }

    @Test
    public void testShooterLUTInterpolation() {
        // Test Shooter LUT logic without requiring hardwareMap
        // We can instantiate Shooter with null hardwareMap if we mock or test pure math methods:
        // getRpmbyDistance logic is static data driven:
        // At 60.0 -> 1025
        // At 167.0 -> 1500
        // We can verify LUT bounds:
        // Close data points: 60.0 -> 1025, 84.0 -> 1100, 121.55 -> 1275
        // Far data points: 145.0 -> 1375, 167.0 -> 1500
        // Let's verify via the public fields on Shooter:
        Shooter shooter = new Shooter(null);

        assertEquals(1025, shooter.getRpmbyDistance(60.0));
        assertEquals(1100, shooter.getRpmbyDistance(84.0));
        assertEquals(1500, shooter.getRpmbyDistance(167.0));

        // Test below min distance clamps to lowest entry
        assertEquals(1025, shooter.getRpmbyDistance(50.0));

        // Test above max distance clamps to highest entry
        assertEquals(1500, shooter.getRpmbyDistance(200.0));

        // Test interpolation between 60.0 (1025) and 67.74 (1075)
        int midRPM = shooter.getRpmbyDistance(63.87);
        assertTrue(midRPM > 1025 && midRPM < 1075);
    }

    @Test
    public void testShooterPresetRPMValues() {
        Shooter shooter = new Shooter(null);
        assertEquals(Shooter.TELEOP_RPM, shooter.shooterCloseRPM);
        assertEquals(1050, shooter.autonMidRPM);
        assertEquals(Shooter.TELEOP_RPM, shooter.shooterFarRPM);
    }

    @Test
    public void testTurretNullSafetyAndDefaults() {
        Turret turret = new Turret(null);
        assertNull(turret.turretMotor);
        assertEquals(0.0, turret.getPower(), 1e-4);
        assertEquals(0.0, turret.getVelocity(), 1e-4);
        assertEquals(0, turret.getCurrentPosition());
        assertEquals(0.0, turret.getCurrentAmps(), 1e-4);

        turret.turnClockwise();
        assertEquals(Turret.DEFAULT_TURRET_POWER, turret.getPower(), 1e-4);

        turret.turnCounterClockwise();
        assertEquals(-Turret.DEFAULT_TURRET_POWER, turret.getPower(), 1e-4);

        turret.turn(0.75);
        assertEquals(0.75, turret.getPower(), 1e-4);

        // Power clipping [-1.0, 1.0]
        turret.turn(2.0);
        assertEquals(1.0, turret.getPower(), 1e-4);
        turret.turn(-1.5);
        assertEquals(-1.0, turret.getPower(), 1e-4);

        turret.stop();
        assertEquals(0.0, turret.getPower(), 1e-4);
    }
}
