package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.CRServo;
import com.qualcomm.robotcore.hardware.DigitalChannel;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.ElapsedTime;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.Telemetry;

public final class FlowerArm {
    // Match the Axon Max's programmed mode and the FTC hardware configuration.
    private static final boolean USE_CONTINUOUS_SERVO = false;
    static final String SERVO_NAME = "flowerServo";
    static final double UP_POSITION = 0.1;
    static final double DOWN_POSITION = 0.58;

    private static final String UPPER_LIMIT_NAME = "flowerUpperLimit";
    private static final boolean UPPER_LIMIT_PRESSED_STATE = false;
    private static final double RAISE_POWER = 0.25;
    private static final double RAISE_TIMEOUT_MS = 1500;
    private static final double LOWER_TRAVEL_MS = 350;

    private enum Command { NONE, RAISE, LOWER }

    private enum State {
        WAITING_TO_HOME, RAISING, RAISED, LOWERING, LOWERED_BY_TIME,
        RAISE_TIMED_OUT, UPPER_SWITCH_STUCK, STOPPED
    }

    private final Servo positionalServo;
    private final CRServo continuousServo;
    private final DigitalChannel upperLimit;
    private final ElapsedTime moveTimer = new ElapsedTime();
    private State state = State.WAITING_TO_HOME;
    private Command requestedCommand = Command.NONE;
    private Command lastCommand = Command.NONE;

    public FlowerArm(HardwareMap hardwareMap) {
        if (USE_CONTINUOUS_SERVO) {
            positionalServo = null;
            continuousServo = hardwareMap.get(CRServo.class, SERVO_NAME);
            continuousServo.setPower(0);
            upperLimit = hardwareMap.get(DigitalChannel.class, UPPER_LIMIT_NAME);
            upperLimit.setMode(DigitalChannel.Mode.INPUT);
        } else {
            continuousServo = null;
            upperLimit = null;
            positionalServo = hardwareMap.get(Servo.class, SERVO_NAME);
            positionalServo.setPosition(UP_POSITION);
        }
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

    boolean isContinuous() {
        return continuousServo != null;
    }

    void setTuningPosition(double position) {
        if (positionalServo != null) positionalServo.setPosition(position);
    }

    public void raise() {
        if (continuousServo == null) {
            positionalServo.setPosition(UP_POSITION);
        } else {
            requestedCommand = Command.RAISE;
        }
    }

    public void lower() {
        if (continuousServo == null) {
            positionalServo.setPosition(DOWN_POSITION);
        } else {
            requestedCommand = Command.LOWER;
        }
    }

    /** Call once per active OpMode loop after processing the arm controls. */
    public void update() {
        if (continuousServo == null) return;

        boolean upperPressed = upperLimit.getState() == UPPER_LIMIT_PRESSED_STATE;
        Command command = requestedCommand;
        requestedCommand = Command.NONE;
        boolean newCommand = command != lastCommand;
        lastCommand = command;

        if (state == State.UPPER_SWITCH_STUCK && !upperPressed) {
            state = State.STOPPED;
        }

        // Home on the first active loop. A held button cannot restart a completed move.
        if (state == State.WAITING_TO_HOME
                || (newCommand && command == Command.RAISE
                && state != State.RAISING && state != State.UPPER_SWITCH_STUCK)) {
            if (upperPressed) {
                stopAt(State.RAISED);
            } else {
                moveTimer.reset();
                continuousServo.setPower(RAISE_POWER);
                state = State.RAISING;
            }
        } else if (newCommand && command == Command.LOWER && state == State.RAISED && upperPressed) {
            moveTimer.reset();
            continuousServo.setPower(-RAISE_POWER);
            state = State.LOWERING;
        }

        if (state == State.RAISING) {
            if (upperPressed) {
                stopAt(State.RAISED);
            } else if (moveTimer.milliseconds() >= RAISE_TIMEOUT_MS) {
                stopAt(State.RAISE_TIMED_OUT);
            }
        } else if (state == State.LOWERING && moveTimer.milliseconds() >= LOWER_TRAVEL_MS) {
            stopAt(upperPressed ? State.UPPER_SWITCH_STUCK : State.LOWERED_BY_TIME);
        }
    }

    public void stop() {
        if (continuousServo != null) {
            requestedCommand = Command.NONE;
            stopAt(State.STOPPED);
        }
    }

    public boolean isMoving() {
        return state == State.RAISING || state == State.LOWERING;
    }

    private void stopAt(State nextState) {
        continuousServo.setPower(0);
        state = nextState;
    }

    /** Returns the commanded positional-servo position, or NaN in continuous mode. */
    public double getPosition() {
        return positionalServo == null ? Double.NaN : positionalServo.getPosition();
    }

    public void addTelemetry(Telemetry telemetry) {
        if (positionalServo != null) {
            telemetry.addData("Flower Arm", "%.2f", getPosition());
        } else {
            telemetry.addData("Flower Arm", state);
        }
    }
}
