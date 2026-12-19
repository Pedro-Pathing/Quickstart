package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.TouchSensor;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;

import java.util.function.BooleanSupplier;
import java.util.function.DoubleConsumer;

public final class FlowerArm {
    private static final String SERVO_NAME = "flowerServo";
    private static final String HOME_SWITCH_NAME = "flowerLimit";
    private static final boolean DIGITAL_HOME_PRESSED_STATE = false;
    private static final double HOME_POWER = 0.25;
    private static final double HOME_TIMEOUT_MS = 1500;
    private static final double LOWER_TRAVEL_MS = 700;

    private enum Command { NONE, HOME, LOWER }

    private enum State {
        WAITING_TO_HOME, UNKNOWN, GOING_UP, HOME, LOWERING, LOWERED_BY_TIME, HOME_TIMED_OUT
    }

    private final DoubleConsumer servoPower;
    private final BooleanSupplier homeSwitchPressed;
    private final ElapsedTime moveTimer;
    private State state = State.WAITING_TO_HOME;
    private Command requestedCommand = Command.NONE;
    private Command lastCommand = Command.NONE;
    private double commandedPower;

    public FlowerArm(HardwareMap hardwareMap) {
        this(hardwareMap.get(CRServo.class, SERVO_NAME)::setPower,
                configureHomeSwitch(hardwareMap), new ElapsedTime());
    }

    FlowerArm(DoubleConsumer servoPower, BooleanSupplier homeSwitchPressed, ElapsedTime moveTimer) {
        this.servoPower = servoPower;
        this.homeSwitchPressed = homeSwitchPressed;
        this.moveTimer = moveTimer;
        setPower(0);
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

        if (newCommand && command == Command.LOWER && state != State.LOWERING) {
            // The floor limits travel even if we start from an unknown position.
            startMove(State.LOWERING, -HOME_POWER);
        } else if (state == State.WAITING_TO_HOME
                || (newCommand && command == Command.HOME && state != State.GOING_UP)) {
            if (homePressed) {
                stopAt(State.HOME);
            } else {
                startMove(State.GOING_UP, HOME_POWER);
            }
        }

        if (state == State.GOING_UP) {
            if (homePressed) {
                // Latch home even if the arm passes the switch and it opens again.
                stopAt(State.HOME);
            } else if (moveTimer.milliseconds() >= HOME_TIMEOUT_MS) {
                stopAt(State.HOME_TIMED_OUT);
            }
        } else if (state == State.LOWERING && moveTimer.milliseconds() >= LOWER_TRAVEL_MS) {
            stopAt(State.LOWERED_BY_TIME);
        }
    }

    public void stop() {
        requestedCommand = Command.NONE;
        lastCommand = Command.NONE;
        stopAt(State.UNKNOWN);
    }

    public boolean isMoving() {
        return state == State.GOING_UP || state == State.LOWERING;
    }

    private void startMove(State nextState, double power) {
        moveTimer.reset();
        setPower(power);
        state = nextState;
    }

    private void stopAt(State nextState) {
        setPower(0);
        state = nextState;
    }

    private void setPower(double power) {
        servoPower.accept(power);
        commandedPower = power;
    }

    public void addTelemetry(Telemetry telemetry) {
        telemetry.addData("Flower Arm", "%s | command %+.2f", state, commandedPower);
        telemetry.addData(HOME_SWITCH_NAME, isHomeSwitchPressed() ? "PRESSED" : "RELEASED");
    }
}
