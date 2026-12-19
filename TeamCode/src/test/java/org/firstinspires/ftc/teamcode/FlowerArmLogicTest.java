package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ElapsedTime;
import org.junit.Test;

import static org.junit.Assert.assertEquals;
import static org.junit.Assert.assertFalse;
import static org.junit.Assert.assertTrue;

public class FlowerArmLogicTest {
    private static final double EPSILON = 1e-6;
    private final TestTimer timer = new TestTimer();
    private boolean homePressed;
    private double power;
    private final FlowerArm arm = new FlowerArm(value -> power = value, () -> homePressed, timer);

    @Test
    public void downFromUnknownStartsImmediatelyAndStopsAfter700Milliseconds() {
        arm.stop();
        arm.lower();
        arm.update();
        assertEquals(-0.25, power, EPSILON);
        assertTrue(arm.isMoving());

        timer.advance(699);
        arm.update();
        assertEquals(-0.25, power, EPSILON);

        timer.advance(1);
        arm.update();
        assertEquals(0.0, power, EPSILON);
        assertFalse(arm.isMoving());
    }

    @Test
    public void passingTheHomeSwitchStopsRaisingAndAllowsDownAfterItReleases() {
        arm.home();
        arm.update();
        assertEquals(0.25, power, EPSILON);

        homePressed = true;
        arm.update();
        assertEquals(0.0, power, EPSILON);
        assertFalse(arm.isMoving());

        homePressed = false;
        arm.update();
        assertEquals(0.0, power, EPSILON);
        arm.lower();
        arm.update();
        assertEquals(-0.25, power, EPSILON);
    }

    @Test
    public void downOverridesStartupHomingAndDoesNotWaitForTheSwitch() {
        arm.update();
        assertEquals(0.25, power, EPSILON);

        arm.lower();
        arm.update();
        assertEquals(-0.25, power, EPSILON);
    }

    @Test
    public void downWorksAfterHomingTimesOut() {
        arm.home();
        arm.update();

        timer.advance(1500);
        arm.home();
        arm.update();
        assertEquals(0.0, power, EPSILON);
        assertFalse(arm.isMoving());

        arm.lower();
        arm.update();
        assertEquals(-0.25, power, EPSILON);
    }

    @Test
    public void holdingDownDoesNotRepeatThePulseEvenWithTheSwitchPressed() {
        homePressed = true;
        arm.lower();
        arm.update();
        assertEquals(-0.25, power, EPSILON);

        timer.advance(700);
        arm.lower();
        arm.update();
        arm.lower();
        arm.update();
        assertEquals(0.0, power, EPSILON);
        assertFalse(arm.isMoving());
    }

    @Test
    public void upAtTheSwitchCompletesHomeWithoutDrivingTheServo() {
        arm.stop();
        homePressed = true;
        arm.home();
        arm.update();
        assertEquals(0.0, power, EPSILON);
        assertFalse(arm.isMoving());
    }

    private static final class TestTimer extends ElapsedTime {
        private long nowNs;

        @Override
        protected long nsNow() {
            return nowNs;
        }

        void advance(long millis) {
            nowNs += millis * 1_000_000;
        }
    }
}
