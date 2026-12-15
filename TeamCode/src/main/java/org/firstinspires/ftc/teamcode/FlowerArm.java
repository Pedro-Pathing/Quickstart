package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.BooleanSupplier;

public final class FlowerArm {
    private static final String SERVO_NAME = "flowerServo";
    private static final String HOME_SWITCH_NAME = "flowerLimit";
    private static final boolean DIGITAL_HOME_PRESSED_STATE = false;
    private static final double HOME_POWER = 0.25;
    private static final double HOME_TIMEOUT_MS = 1500;
    private static final double LOWER_TRAVEL_MS = 700;

    private enum Command { NONE, HOME, LOWER }

    private enum State {
        WAITING_TO_HOME, HOMING, HOME, LOWERING, LOWERED_BY_TIME,
        HOME_TIMED_OUT, HOME_SWITCH_STUCK, STOPPED
    }

    private final CRServo servo;
    private final BooleanSupplier homeSwitchPressed;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private State state = State.WAITING_TO_HOME;
    private Command requestedCommand = Command.NONE;
    private Command lastCommand = Command.NONE;

    public FlowerArm(HardwareMap hardwareMap) {
        servo = hardwareMap.get(CRServo.class, SERVO_NAME);
        servo.setPower(0);
        homeSwitchPressed = configureHomeSwitch(hardwareMap);
    }

    private static BooleanSupplier configureHomeSwitch(HardwareMap hardwareMap) {
        TouchSensor touchSensor = hardwareMap.tryGet(TouchSensor.class, HOME_SWITCH_NAME);
        if (touchSensor != null) return touchSensor::isPressed;

        DigitalChannel digitalSwitch = hardwareMap.get(DigitalChannel.class, HOME_SWITCH_NAME);
        digitalSwitch.setMode(DigitalChannel.Mode.INPUT);
        return () -> digitalSwitch.getState() == DIGITAL_HOME_PRESSED_STATE;
    }

    boolean isHomeSwitchPressed() {
        return homeSwitchPressed.getAsBoolean();
    }

    /** Allows diagnostic and autonomous OpModes to run without a configured arm. */
    public static FlowerArm tryCreate(HardwareMap hardwareMap) {
        try {
            return new FlowerArm(hardwareMap);
        } catch (IllegalArgumentException error) {
            RobotLog.ww("FlowerArm", "Arm unavailable: %s", error.getMessage());
            return null;
        }
    }

    public void home() {
        requestedCommand = Command.HOME;
    }

    public void lower() {
        requestedCommand = Command.LOWER;
    }

    /** Call once per active OpMode loop after processing the arm controls. */
    public void update() {
        boolean homePressed = isHomeSwitchPressed();
        Command command = requestedCommand;
        requestedCommand = Command.NONE;
        boolean newCommand = command != lastCommand;
        lastCommand = command;

        if (!homePressed && (state == State.HOME || state == State.HOME_SWITCH_STUCK)) {
            state = State.STOPPED;
        }

        // Home on the first active loop. A held button cannot restart a completed move.
        if (state == State.WAITING_TO_HOME
                || (newCommand && command == Command.HOME
                && state != State.HOMING && state != State.HOME_SWITCH_STUCK)) {
            if (homePressed) {
                stopAt(State.HOME);
            } else {
                moveTimer.reset();
                servo.setPower(HOME_POWER);
                state = State.HOMING;
            }
        } else if (newCommand && command == Command.LOWER && state == State.HOME && homePressed) {
            moveTimer.reset();
            servo.setPower(-HOME_POWER);
            state = State.LOWERING;
        }

        if (state == State.HOMING) {
            if (homePressed) {
                stopAt(State.HOME);
            } else if (moveTimer.milliseconds() >= HOME_TIMEOUT_MS) {
                stopAt(State.HOME_TIMED_OUT);
            }
        } else if (state == State.LOWERING && moveTimer.milliseconds() >= LOWER_TRAVEL_MS) {
            stopAt(homePressed ? State.HOME_SWITCH_STUCK : State.LOWERED_BY_TIME);
        }
    }

    public void stop() {
        requestedCommand = Command.NONE;
        stopAt(State.STOPPED);
    }

    public boolean isMoving() {
        return state == State.HOMING || state == State.LOWERING;
    }

    private void stopAt(State nextState) {
        servo.setPower(0);
        state = nextState;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower Arm", state);
    }
}
