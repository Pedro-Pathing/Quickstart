package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;

/** Estimates how many pollen balls the robot holds from intake voltage dips. */
public class PollenTracker {
    public static final int MAX_CAPACITY = 4;
    public static double POLLEN_DIP_MIN = 0.15;
    public static double BASELINE_ALPHA = 0.98;
    public static double VALLEY_RISE_THRESHOLD = 0.08;
    public static double VALLEY_DROP_THRESHOLD = 0.10;
    public static double RECOVERY_RESET_THRESHOLD = 0.08;
    public static long MIN_BALL_INTERVAL_MS = 200;
    public static double INTAKE_POWER_THRESHOLD = 0.10;
    public static double DRIVETRAIN_SUPPRESSION_THRESHOLD = 0.60;

    private enum TrackerState {
        IDLE,
        IN_DIP,
        SADDLE_RECOVERY
    }

    private final HardwareMap hardwareMap;
    private final Intake intake;
    private int count;
    private TrackerState state = TrackerState.IDLE;

    private double baselineVoltage = -1.0;
    private double currentVoltage = 12.0;
    private double dipMinVoltage = 12.0;
    private double saddlePeakVoltage = 12.0;

    private long lastBallEventTimeMs = 0;
    private long saddleEntryTimeMs = 0;
    private boolean justReachedFull = false;

    public PollenTracker(HardwareMap hardwareMap, Intake intake) {
        this.hardwareMap = hardwareMap;
        this.intake = intake;
    }

    public void update(double drivetrainMagnitude) {
        double voltage = readHardwareVoltage();
        double intakePower = intake == null || intake.isFeeding() ? 0.0 : intake.getPower();
        processVoltageSample(voltage, intakePower, drivetrainMagnitude, System.currentTimeMillis());
    }

    public synchronized void processVoltageSample(double voltage, double intakePower, double drivetrainMagnitude, long timeMs) {
        this.currentVoltage = voltage;
        if (baselineVoltage < 0) {
            baselineVoltage = voltage;
        }
        double currentDip = Math.max(0.0, baselineVoltage - voltage);

        boolean isIntaking = intakePower > INTAKE_POWER_THRESHOLD;
        boolean isReversing = intakePower < -INTAKE_POWER_THRESHOLD;
        boolean isIntakeActive = isIntaking || isReversing;

        if (!isIntakeActive) {
            state = TrackerState.IDLE;
            if (currentDip < POLLEN_DIP_MIN) {
                updateBaseline(voltage);
            }
            return;
        }

        switch (state) {
            case IDLE:
                if (currentDip < POLLEN_DIP_MIN) {
                    updateBaseline(voltage);
                } else {
                    if (drivetrainMagnitude > DRIVETRAIN_SUPPRESSION_THRESHOLD) {
                        double intakeCurrent = getIntakeCurrentAmps();
                        if (intakeCurrent < 2.0) {
                            return;
                        }
                    }
                    state = TrackerState.IN_DIP;
                    dipMinVoltage = voltage;
                }
                break;

            case IN_DIP:
                if (voltage < dipMinVoltage) {
                    dipMinVoltage = voltage;
                }

                double riseFromMin = voltage - dipMinVoltage;
                if (riseFromMin >= VALLEY_RISE_THRESHOLD) {
                    if (timeMs - lastBallEventTimeMs >= MIN_BALL_INTERVAL_MS) {
                        if (isIntaking) {
                            addPollen();
                        } else {
                            removePollen();
                        }
                        lastBallEventTimeMs = timeMs;
                    }
                    saddlePeakVoltage = voltage;
                    saddleEntryTimeMs = timeMs;
                    state = TrackerState.SADDLE_RECOVERY;
                }
                break;

            case SADDLE_RECOVERY:
                if (voltage > saddlePeakVoltage) {
                    saddlePeakVoltage = voltage;
                }
                double dropFromSaddle = saddlePeakVoltage - voltage;
                boolean significantDip = (baselineVoltage - voltage) >= POLLEN_DIP_MIN;

                if (dropFromSaddle >= VALLEY_DROP_THRESHOLD && significantDip) {
                    state = TrackerState.IN_DIP;
                    dipMinVoltage = voltage;
                } else if ((baselineVoltage - voltage) < RECOVERY_RESET_THRESHOLD) {
                    state = TrackerState.IDLE;
                } else if (timeMs - saddleEntryTimeMs > 800) {
                    state = TrackerState.IDLE;
                }
                break;
        }
    }

    private void updateBaseline(double voltage) {
        baselineVoltage = (BASELINE_ALPHA * baselineVoltage) + ((1.0 - BASELINE_ALPHA) * voltage);
    }

    private double readHardwareVoltage() {
        double minV = Double.POSITIVE_INFINITY;
        if (hardwareMap != null && hardwareMap.voltageSensor != null) {
            for (VoltageSensor sensor : hardwareMap.voltageSensor) {
                double v = sensor.getVoltage();
                if (v > 0) {
                    minV = Math.min(minV, v);
                }
            }
        }
        return (minV == Double.POSITIVE_INFINITY) ? (currentVoltage > 0 ? currentVoltage : 12.0) : minV;
    }

    private double getIntakeCurrentAmps() {
        if (intake != null && intake.intakeMotor != null) {
            try {
                return intake.intakeMotor.getCurrent(CurrentUnit.AMPS);
            } catch (Exception ignored) {}
        }
        return -1.0;
    }

    public synchronized boolean addPollen() {
        if (count >= MAX_CAPACITY) return false;
        count++;
        if (count == MAX_CAPACITY) justReachedFull = true;
        return true;
    }

    public synchronized boolean removePollen() {
        if (count == 0) return false;
        count--;
        justReachedFull = false;
        return true;
    }

    public synchronized void clear() {
        count = 0;
        justReachedFull = false;
        state = TrackerState.IDLE;
    }

    public synchronized int getCount() {
        return count;
    }

    public synchronized boolean isEmpty() {
        return count == 0;
    }

    public synchronized boolean isFull() {
        return count == MAX_CAPACITY;
    }

    public synchronized boolean checkAndClearFullCapacityAlert() {
        boolean fullAlert = justReachedFull;
        justReachedFull = false;
        return fullAlert;
    }

    public synchronized void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;
        telemetry.addData("Estimated Pollen", "%d/%d", count, MAX_CAPACITY);
        if (isFull()) telemetry.addLine("Pollen capacity reached");
    }
}
