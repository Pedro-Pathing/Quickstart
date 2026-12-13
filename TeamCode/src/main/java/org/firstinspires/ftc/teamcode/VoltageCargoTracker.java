package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareDevice;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.VoltageSensor;
import org.firstinspires.ftc.robotcore.external.Telemetry;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.TempUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;

import java.util.AbstractMap;
import java.util.ArrayDeque;
import java.util.ArrayList;
import java.util.Collections;
import java.util.Comparator;
import java.util.Deque;
import java.util.LinkedHashMap;
import java.util.List;
import java.util.Locale;
import java.util.Map;
import java.util.Set;

/**
 * Unified voltage-based cargo tracking and per-component power/battery drain monitor
 * for the 2026–2027 FTC game BIOBUZZ™.
 *
 * <p>Combines:
 * <ul>
 *   <li>Cargo tracking (Pollen vs. Nectar count and FIFO queue) using REV Control Hub voltage dips.</li>
 *   <li>Per-component power/voltage drain diagnostics across every {@link LynxModule} hub,
 *       every configured {@link DcMotorEx} motor, and unaccounted/auxiliary draw
 *       (servos, Limelight, Pinpoint, wiring), with idle-drain alerts and cumulative mAh.</li>
 * </ul>
 * </p>
 */
public class VoltageCargoTracker {

    // ── Cargo Tracker Constants ───────────────────────────────────
    public static final int MAX_CAPACITY = 4;
    public static double POLLEN_DIP_MIN = 0.15;
    public static double NECTAR_DIP_MIN = 0.35;
    public static double BASELINE_ALPHA = 0.98;
    public static double VALLEY_RISE_THRESHOLD = 0.08;
    public static double VALLEY_DROP_THRESHOLD = 0.10;
    public static double RECOVERY_RESET_THRESHOLD = 0.08;
    public static long MIN_BALL_INTERVAL_MS = 200;
    public static double INTAKE_POWER_THRESHOLD = 0.10;
    public static double DRIVETRAIN_SUPPRESSION_THRESHOLD = 0.60;

    // ── Power Drain Monitor Constants ─────────────────────────────
    public static final long DEFAULT_POWER_SAMPLE_INTERVAL_MS = 150L;
    public static final double IDLE_POWER_THRESHOLD = 0.05;
    public static final double IDLE_DRAIN_AMPS_THRESHOLD = 1.0;
    public static final double AUX_HIGH_DRAIN_AMPS_THRESHOLD = 2.0;

    public enum TrackerState {
        IDLE,
        IN_DIP,
        SADDLE_RECOVERY
    }

    /**
     * Represents the two spherical scoring elements in the 2026–2027 FTC game BIOBUZZ™:
     * - POLLEN: 2.8" diameter neutral ball.
     * - NECTAR: 3.6" diameter alliance ball (larger, denser).
     *
     * Robots are restricted to holding a maximum of 4 scoring elements at any time.
     */
    public enum CargoType {
        POLLEN(2.8, "Pollen", 'P'),
        NECTAR(3.6, "Nectar", 'N');

        private final double diameterInches;
        private final String displayName;
        private final char code;

        CargoType(double diameterInches, String displayName, char code) {
            this.diameterInches = diameterInches;
            this.displayName = displayName;
            this.code = code;
        }

        public double getDiameterInches() { return diameterInches; }
        public String getDisplayName() { return displayName; }
        public char getCode() { return code; }

        @Override
        public String toString() { return displayName; }
    }

    public static class HubReading {
        public final String name;
        public final int moduleAddress;
        public final double busVoltage;
        public final double aux5vVoltage;
        public final double totalCurrentAmps;
        public final double temperatureC;
        public final double i2cCurrentAmps;
        public final double gpioCurrentAmps;

        public HubReading(String name, int moduleAddress, double busVoltage,
                          double aux5vVoltage, double totalCurrentAmps, double temperatureC) {
            this(name, moduleAddress, busVoltage, aux5vVoltage, totalCurrentAmps, temperatureC, 0.0, 0.0);
        }

        public HubReading(String name, int moduleAddress, double busVoltage,
                          double aux5vVoltage, double totalCurrentAmps, double temperatureC,
                          double i2cCurrentAmps, double gpioCurrentAmps) {
            this.name = name;
            this.moduleAddress = moduleAddress;
            this.busVoltage = busVoltage;
            this.aux5vVoltage = aux5vVoltage;
            this.totalCurrentAmps = totalCurrentAmps;
            this.temperatureC = temperatureC;
            this.i2cCurrentAmps = Math.max(0.0, i2cCurrentAmps);
            this.gpioCurrentAmps = Math.max(0.0, gpioCurrentAmps);
        }
    }

    public static class ComponentStats {
        public final String name;
        public double commandedPower;
        public double currentAmps;
        public double watts;
        public double sharePercent;
        public double peakAmps;
        public double cumulativeMah;
        public boolean idleDrainFlag;

        public ComponentStats(String name) {
            this.name = name;
        }
    }

    // ── Cargo Tracker State ───────────────────────────────────────
    private final HardwareMap hardwareMap;
    private final Intake intake;
    private final Deque<CargoType> cargoQueue = new ArrayDeque<>(MAX_CAPACITY);
    private TrackerState state = TrackerState.IDLE;

    private double baselineVoltage = -1.0;
    private double currentVoltage = 12.0;
    private double currentDip = 0.0;
    private double dipMinVoltage = 12.0;
    private double maxDipInEvent = 0.0;
    private double saddlePeakVoltage = 12.0;

    private long lastBallEventTimeMs = 0;
    private long saddleEntryTimeMs = 0;
    private boolean justReachedFull = false;

    private CargoType lastDetectedType = null;
    private double lastDetectedDip = 0.0;

    // ── Power Drain Monitor State ─────────────────────────────────
    private final List<LynxModule> hubs = new ArrayList<>();
    private final List<String> hubNames = new ArrayList<>();
    private final Map<String, DcMotorEx> motors = new LinkedHashMap<>();

    private final List<HubReading> lastHubReadings = new ArrayList<>();
    private final Map<String, ComponentStats> motorStats = new LinkedHashMap<>();
    private final ComponentStats auxStats = new ComponentStats("Aux/Servos/USB");
    private final ComponentStats i2cBusStats = new ComponentStats("I2C (Pinpoint/IMU)");
    private final ComponentStats gpioBusStats = new ComponentStats("GPIO/Analog (Encoder)");
    private final ComponentStats servoUsbStats = new ComponentStats("Servos/USB (Limelight)");

    private final long powerSampleIntervalMs;
    private long powerStartTimeMs = -1L;
    private long lastPowerSampleTimeMs = -1L;

    private double startVoltage = -1.0;
    private double busVoltage = 12.0;
    private double minVoltage = Double.POSITIVE_INFINITY;
    private double totalHubAmps = 0.0;
    private double totalWatts = 0.0;
    private double totalMah = 0.0;

    public VoltageCargoTracker(HardwareMap hardwareMap, Intake intake) {
        this(hardwareMap, intake, DEFAULT_POWER_SAMPLE_INTERVAL_MS);
    }

    public VoltageCargoTracker(HardwareMap hardwareMap, Intake intake, long powerSampleIntervalMs) {
        this.hardwareMap = hardwareMap;
        this.intake = intake;
        this.powerSampleIntervalMs = Math.max(20L, powerSampleIntervalMs);
        if (hardwareMap != null) {
            discoverPowerHardware(hardwareMap);
        }
    }

    public VoltageCargoTracker(HardwareMap hardwareMap) {
        this(hardwareMap, null);
    }

    public VoltageCargoTracker() {
        this(null, null);
    }

    private void discoverPowerHardware(HardwareMap hw) {
        try {
            List<LynxModule> allHubs = hw.getAll(LynxModule.class);
            if (allHubs != null) {
                int idx = 1;
                for (LynxModule hub : allHubs) {
                    if (hub == null) continue;
                    hubs.add(hub);
                    hubNames.add(firstNameOf(hw, hub, "Hub " + idx));
                    idx++;
                }
            }
        } catch (Exception ignored) {}

        try {
            List<DcMotorEx> allMotors = hw.getAll(DcMotorEx.class);
            if (allMotors != null) {
                List<Map.Entry<String, DcMotorEx>> discovered = new ArrayList<>();
                int idx = 1;
                for (DcMotorEx motor : allMotors) {
                    if (motor == null) continue;
                    String name = firstNameOf(hw, motor, "motor" + idx);
                    discovered.add(new AbstractMap.SimpleEntry<>(name, motor));
                    idx++;
                }
                Collections.sort(discovered, new Comparator<Map.Entry<String, DcMotorEx>>() {
                    @Override
                    public int compare(Map.Entry<String, DcMotorEx> a, Map.Entry<String, DcMotorEx> b) {
                        return a.getKey().compareTo(b.getKey());
                    }
                });
                for (Map.Entry<String, DcMotorEx> entry : discovered) {
                    motors.put(entry.getKey(), entry.getValue());
                    motorStats.put(entry.getKey(), new ComponentStats(entry.getKey()));
                }
            }
        } catch (Exception ignored) {}
    }

    private static String firstNameOf(HardwareMap hw, HardwareDevice device, String fallback) {
        try {
            Set<String> names = hw.getNamesOf(device);
            if (names != null && !names.isEmpty()) {
                return names.iterator().next();
            }
        } catch (Exception ignored) {}
        return fallback;
    }

    // ── Main Update Loop ──────────────────────────────────────────

    public void update() {
        update(0.0);
    }

    /**
     * Updates both the voltage-dip cargo tracker and the rate-limited per-component power monitor.
     */
    public void update(double drivetrainMagnitude) {
        double v = readHardwareVoltage();
        double p = getIntakePower();
        long now = System.currentTimeMillis();
        processVoltageSample(v, p, drivetrainMagnitude, now);
        updatePowerMonitor(now, v);
    }

    /**
     * Updates only the rate-limited per-component power/battery drain monitor.
     */
    public void updatePowerMonitor() {
        long now = System.currentTimeMillis();
        updatePowerMonitor(now, readHardwareVoltage());
    }

    private void updatePowerMonitor(long nowMs, double fallbackVoltage) {
        if (lastPowerSampleTimeMs >= 0 && (nowMs - lastPowerSampleTimeMs) < powerSampleIntervalMs) {
            return;
        }

        List<HubReading> hubReadings = new ArrayList<>();
        for (int i = 0; i < hubs.size(); i++) {
            LynxModule hub = hubs.get(i);
            String name = hubNames.get(i);
            try {
                double vBus = safePositive(hub.getInputVoltage(VoltageUnit.VOLTS));
                double vAux = safePositive(hub.getAuxiliaryVoltage(VoltageUnit.VOLTS));
                double amps = safePositive(hub.getCurrent(CurrentUnit.AMPS));
                double i2cAmps = 0.0;
                double gpioAmps = 0.0;
                try { i2cAmps = safePositive(hub.getI2cBusCurrent(CurrentUnit.AMPS)); } catch (Exception ignored) {}
                try { gpioAmps = safePositive(hub.getGpioBusCurrent(CurrentUnit.AMPS)); } catch (Exception ignored) {}
                double tempC = hub.getTemperature(TempUnit.CELSIUS);
                int addr = hub.getModuleAddress();
                hubReadings.add(new HubReading(name, addr, vBus, vAux, amps, tempC, i2cAmps, gpioAmps));
            } catch (Exception ignored) {}
        }

        Map<String, Double> motorAmpsMap = new LinkedHashMap<>();
        Map<String, Double> motorPowerMap = new LinkedHashMap<>();
        for (Map.Entry<String, DcMotorEx> entry : motors.entrySet()) {
            String name = entry.getKey();
            DcMotorEx motor = entry.getValue();
            double amps = 0.0;
            double power = 0.0;
            try {
                amps = safePositive(motor.getCurrent(CurrentUnit.AMPS));
            } catch (Exception ignored) {}
            try {
                power = motor.getPower();
            } catch (Exception ignored) {}
            motorAmpsMap.put(name, amps);
            motorPowerMap.put(name, power);
        }

        processPowerSample(nowMs, hubReadings, fallbackVoltage, motorAmpsMap, motorPowerMap);
    }

    /**
     * Resets cumulative power-monitor session statistics (start voltage, min voltage, peaks, mAh).
     */
    public synchronized void resetPowerMonitor() {
        powerStartTimeMs = -1L;
        lastPowerSampleTimeMs = -1L;
        startVoltage = -1.0;
        minVoltage = Double.POSITIVE_INFINITY;
        totalHubAmps = 0.0;
        totalWatts = 0.0;
        totalMah = 0.0;
        lastHubReadings.clear();
        for (ComponentStats stats : motorStats.values()) {
            resetComponentStats(stats);
        }
        resetComponentStats(auxStats);
        resetComponentStats(i2cBusStats);
        resetComponentStats(gpioBusStats);
        resetComponentStats(servoUsbStats);
    }

    private static void resetComponentStats(ComponentStats stats) {
        stats.commandedPower = 0.0;
        stats.currentAmps = 0.0;
        stats.watts = 0.0;
        stats.sharePercent = 0.0;
        stats.peakAmps = 0.0;
        stats.cumulativeMah = 0.0;
        stats.idleDrainFlag = false;
    }

    /**
     * Pure, hardware-decoupled power sample processor for JVM unit testing and hardware updates.
     */
    public synchronized void processPowerSample(long nowMs,
                                                List<HubReading> hubReadings,
                                                double fallbackVoltage,
                                                Map<String, Double> motorAmpsMap,
                                                Map<String, Double> motorPowerMap) {
        if (powerStartTimeMs < 0) {
            powerStartTimeMs = nowMs;
        }
        long dtMs = (lastPowerSampleTimeMs >= 0) ? Math.max(0L, nowMs - lastPowerSampleTimeMs) : 0L;
        lastPowerSampleTimeMs = nowMs;

        lastHubReadings.clear();
        if (hubReadings != null) {
            lastHubReadings.addAll(hubReadings);
        }

        double minHubVoltage = Double.POSITIVE_INFINITY;
        double sumHubAmps = 0.0;
        double sumI2cAmps = 0.0;
        double sumGpioAmps = 0.0;
        for (HubReading reading : lastHubReadings) {
            if (reading.busVoltage > 0.0) {
                minHubVoltage = Math.min(minHubVoltage, reading.busVoltage);
            }
            sumHubAmps += Math.max(0.0, reading.totalCurrentAmps);
            sumI2cAmps += Math.max(0.0, reading.i2cCurrentAmps);
            sumGpioAmps += Math.max(0.0, reading.gpioCurrentAmps);
        }

        if (minHubVoltage != Double.POSITIVE_INFINITY) {
            busVoltage = minHubVoltage;
        } else if (fallbackVoltage > 0.0) {
            busVoltage = fallbackVoltage;
        }

        if (startVoltage < 0.0 && busVoltage > 0.0) {
            startVoltage = busVoltage;
        }
        if (busVoltage > 0.0) {
            minVoltage = Math.min(minVoltage, busVoltage);
        }

        double sumMotorAmps = 0.0;
        if (motorAmpsMap != null) {
            for (Map.Entry<String, Double> entry : motorAmpsMap.entrySet()) {
                String name = entry.getKey();
                double amps = Math.max(0.0, entry.getValue() != null ? entry.getValue() : 0.0);
                double power = (motorPowerMap != null && motorPowerMap.get(name) != null)
                        ? motorPowerMap.get(name) : 0.0;

                ComponentStats stats = motorStats.get(name);
                if (stats == null) {
                    stats = new ComponentStats(name);
                    motorStats.put(name, stats);
                }
                stats.commandedPower = power;
                stats.currentAmps = amps;
                stats.watts = computeWatts(busVoltage, amps);
                stats.peakAmps = Math.max(stats.peakAmps, amps);
                stats.cumulativeMah += computeDeltaMah(amps, dtMs);
                stats.idleDrainFlag = isIdleDrain(power, amps);
                sumMotorAmps += amps;
            }
        }

        double effectiveTotalAmps = (sumHubAmps > 0.0) ? Math.max(sumHubAmps, sumMotorAmps) : sumMotorAmps;
        double auxAmps = computeUnaccountedAmps(sumHubAmps, sumMotorAmps);
        double servoUsbAmps = Math.max(0.0, auxAmps - sumI2cAmps - sumGpioAmps);

        totalHubAmps = effectiveTotalAmps;
        totalWatts = computeWatts(busVoltage, effectiveTotalAmps);
        totalMah += computeDeltaMah(effectiveTotalAmps, dtMs);

        updateNonMotorStats(auxStats, auxAmps, effectiveTotalAmps, dtMs, AUX_HIGH_DRAIN_AMPS_THRESHOLD);
        updateNonMotorStats(i2cBusStats, sumI2cAmps, effectiveTotalAmps, dtMs, 0.5);
        updateNonMotorStats(gpioBusStats, sumGpioAmps, effectiveTotalAmps, dtMs, 0.5);
        updateNonMotorStats(servoUsbStats, servoUsbAmps, effectiveTotalAmps, dtMs, AUX_HIGH_DRAIN_AMPS_THRESHOLD);

        for (ComponentStats stats : motorStats.values()) {
            stats.sharePercent = computeSharePercent(stats.currentAmps, effectiveTotalAmps);
        }
    }

    private void updateNonMotorStats(ComponentStats stats,
                                     double amps,
                                     double effectiveTotalAmps,
                                     long dtMs,
                                     double highDrainThresholdAmps) {
        stats.commandedPower = 0.0;
        stats.currentAmps = amps;
        stats.watts = computeWatts(busVoltage, amps);
        stats.peakAmps = Math.max(stats.peakAmps, amps);
        stats.cumulativeMah += computeDeltaMah(amps, dtMs);
        stats.sharePercent = computeSharePercent(amps, effectiveTotalAmps);
        stats.idleDrainFlag = amps >= highDrainThresholdAmps;
    }

    // ── Cargo Dip State Machine ───────────────────────────────────

    public synchronized void processVoltageSample(double voltage, double intakePower, double drivetrainMagnitude, long timeMs) {
        this.currentVoltage = voltage;
        if (baselineVoltage < 0) {
            baselineVoltage = voltage;
        }
        this.currentDip = Math.max(0.0, baselineVoltage - voltage);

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
                        if (intakeCurrent <= 0.0 || intakeCurrent < 2.0) {
                            return;
                        }
                    }
                    state = TrackerState.IN_DIP;
                    dipMinVoltage = voltage;
                    maxDipInEvent = currentDip;
                }
                break;

            case IN_DIP:
                if (voltage < dipMinVoltage) {
                    dipMinVoltage = voltage;
                }
                maxDipInEvent = Math.max(maxDipInEvent, baselineVoltage - voltage);

                double riseFromMin = voltage - dipMinVoltage;
                if (riseFromMin >= VALLEY_RISE_THRESHOLD) {
                    if (timeMs - lastBallEventTimeMs >= MIN_BALL_INTERVAL_MS) {
                        if (isIntaking) {
                            CargoType type = (maxDipInEvent >= NECTAR_DIP_MIN) ? CargoType.NECTAR : CargoType.POLLEN;
                            addCargo(type);
                            lastDetectedType = type;
                            lastDetectedDip = maxDipInEvent;
                            lastBallEventTimeMs = timeMs;
                        } else if (isReversing) {
                            CargoType ejected = popEjectCargo();
                            lastDetectedType = ejected;
                            lastDetectedDip = maxDipInEvent;
                            lastBallEventTimeMs = timeMs;
                        }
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
                    maxDipInEvent = baselineVoltage - voltage;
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

    public double readHardwareVoltage() {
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

    public double getIntakePower() {
        if (intake != null && intake.intakeMotor != null) {
            return intake.intakeMotor.getPower();
        }
        return 0.0;
    }

    public double getIntakeCurrentAmps() {
        if (intake != null && intake.intakeMotor != null) {
            try {
                return intake.intakeMotor.getCurrent(CurrentUnit.AMPS);
            } catch (Exception ignored) {}
        }
        return -1.0;
    }

    private static double safePositive(double val) {
        if (Double.isNaN(val) || Double.isInfinite(val) || val < 0.0) {
            return 0.0;
        }
        return val;
    }

    // ── Pure Power Calculation Helpers (Unit-Testable) ────────────

    public static double computeWatts(double voltage, double amps) {
        return Math.max(0.0, voltage) * Math.max(0.0, amps);
    }

    public static double computeUnaccountedAmps(double totalHubAmps, double sumMotorAmps) {
        return Math.max(0.0, totalHubAmps - sumMotorAmps);
    }

    public static double computeSharePercent(double componentAmps, double totalAmps) {
        if (totalAmps <= 1e-6) {
            return 0.0;
        }
        return Math.max(0.0, Math.min(100.0, (componentAmps / totalAmps) * 100.0));
    }

    public static double computeDeltaMah(double amps, long dtMs) {
        if (amps <= 0.0 || dtMs <= 0L) {
            return 0.0;
        }
        return (amps * dtMs) / 3600.0;
    }

    public static boolean isIdleDrain(double commandedPower, double currentAmps) {
        return Math.abs(commandedPower) < IDLE_POWER_THRESHOLD
                && currentAmps >= IDLE_DRAIN_AMPS_THRESHOLD;
    }

    public static double computeVoltageDropRatePerMin(double startV, double currentV, long elapsedMs) {
        if (startV <= 0.0 || elapsedMs < 1000L) {
            return 0.0;
        }
        double elapsedMin = elapsedMs / 60000.0;
        return Math.max(0.0, (startV - currentV) / elapsedMin);
    }

    // ── Cargo Queue Operations ────────────────────────────────────

    public synchronized boolean addCargo(CargoType type) {
        if (type == null) return false;
        if (cargoQueue.size() < MAX_CAPACITY) {
            cargoQueue.addLast(type);
            if (cargoQueue.size() == MAX_CAPACITY) {
                justReachedFull = true;
            }
            return true;
        }
        return false;
    }

    public synchronized CargoType popShooterCargo() {
        CargoType popped = cargoQueue.pollFirst();
        justReachedFull = false;
        return popped;
    }

    public synchronized CargoType popEjectCargo() {
        CargoType popped = cargoQueue.pollLast();
        justReachedFull = false;
        return popped;
    }

    public synchronized void clear() {
        cargoQueue.clear();
        justReachedFull = false;
    }

    public synchronized int getCount() { return cargoQueue.size(); }

    public synchronized int getPollenCount() {
        int count = 0;
        for (CargoType c : cargoQueue) {
            if (c == CargoType.POLLEN) count++;
        }
        return count;
    }

    public synchronized int getNectarCount() {
        int count = 0;
        for (CargoType c : cargoQueue) {
            if (c == CargoType.NECTAR) count++;
        }
        return count;
    }

    public synchronized boolean isFull() { return cargoQueue.size() >= MAX_CAPACITY; }
    public synchronized boolean isEmpty() { return cargoQueue.isEmpty(); }
    public synchronized List<CargoType> getCargoList() { return new ArrayList<>(cargoQueue); }

    public synchronized boolean checkAndClearFullCapacityAlert() {
        if (justReachedFull) {
            justReachedFull = false;
            return true;
        }
        return false;
    }

    // ── Cargo & Power Accessors ───────────────────────────────────

    public double getBatteryVoltage() { return currentVoltage; }
    public double getBaselineVoltage() { return baselineVoltage; }
    public double getCurrentDip() { return currentDip; }
    public TrackerState getState() { return state; }
    public CargoType getLastDetectedType() { return lastDetectedType; }
    public double getLastDetectedDip() { return lastDetectedDip; }
    public void setBaselineVoltage(double baselineVoltage) { this.baselineVoltage = baselineVoltage; }

    public synchronized double getBusVoltage() { return busVoltage; }
    public synchronized double getStartVoltage() { return startVoltage; }
    public synchronized double getMinVoltage() { return minVoltage == Double.POSITIVE_INFINITY ? busVoltage : minVoltage; }
    public synchronized double getVoltageDrop() { return startVoltage > 0.0 ? Math.max(0.0, startVoltage - busVoltage) : 0.0; }
    public synchronized double getTotalHubAmps() { return totalHubAmps; }
    public synchronized double getTotalWatts() { return totalWatts; }
    public synchronized double getTotalMah() { return totalMah; }
    public synchronized ComponentStats getAuxStats() { return auxStats; }
    public synchronized ComponentStats getI2cBusStats() { return i2cBusStats; }
    public synchronized ComponentStats getGpioBusStats() { return gpioBusStats; }
    public synchronized ComponentStats getServoUsbStats() { return servoUsbStats; }
    public synchronized Map<String, ComponentStats> getMotorStats() { return new LinkedHashMap<>(motorStats); }
    public synchronized List<HubReading> getLastHubReadings() { return new ArrayList<>(lastHubReadings); }

    public synchronized double getDrainRateVoltsPerMin() {
        if (powerStartTimeMs < 0 || lastPowerSampleTimeMs < 0) return 0.0;
        return computeVoltageDropRatePerMin(startVoltage, busVoltage, lastPowerSampleTimeMs - powerStartTimeMs);
    }

    public synchronized ComponentStats getTopCurrentComponent() {
        ComponentStats top = servoUsbStats;
        if (i2cBusStats.currentAmps > top.currentAmps) top = i2cBusStats;
        if (gpioBusStats.currentAmps > top.currentAmps) top = gpioBusStats;
        for (ComponentStats stats : motorStats.values()) {
            if (stats.currentAmps > top.currentAmps) {
                top = stats;
            }
        }
        return top;
    }

    public synchronized ComponentStats getTopEnergyComponent() {
        ComponentStats top = servoUsbStats;
        if (i2cBusStats.cumulativeMah > top.cumulativeMah) top = i2cBusStats;
        if (gpioBusStats.cumulativeMah > top.cumulativeMah) top = gpioBusStats;
        for (ComponentStats stats : motorStats.values()) {
            if (stats.cumulativeMah > top.cumulativeMah) {
                top = stats;
            }
        }
        return top;
    }

    // ── Telemetry ─────────────────────────────────────────────────

    /**
     * Emits both cargo status telemetry and per-component power/battery drain telemetry.
     */
    public synchronized void addTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;
        addCargoTelemetry(telemetry);
        addPowerTelemetry(telemetry);
    }

    public synchronized void addCargoTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;
        int count = getCount();
        int pollen = getPollenCount();
        int nectar = getNectarCount();

        StringBuilder pips = new StringBuilder();
        for (int i = 0; i < MAX_CAPACITY; i++) {
            pips.append(i < count ? "●" : "○");
        }

        StringBuilder queueStr = new StringBuilder("[ ");
        if (cargoQueue.isEmpty()) {
            queueStr.append("EMPTY ");
        } else {
            for (CargoType c : cargoQueue) {
                queueStr.append(c.getCode()).append(" ");
            }
        }
        queueStr.append("] -> Shooter");

        String intakeState = "IDLE";
        double p = getIntakePower();
        if (p > INTAKE_POWER_THRESHOLD) intakeState = "INTAKING";
        else if (p < -INTAKE_POWER_THRESHOLD) intakeState = "REVERSING";

        telemetry.addLine("=== CARGO STATUS ===");
        telemetry.addData("Cargo Count", String.format(Locale.US, "[%s] %d/%d (Pollen: %d, Nectar: %d)",
                pips.toString(), count, MAX_CAPACITY, pollen, nectar));
        telemetry.addData("Queue (FIFO)", queueStr.toString());
        telemetry.addData("Battery", String.format(Locale.US, "%.2f V (Dip: %.2f V)", currentVoltage, currentDip));
        telemetry.addData("Intake State", intakeState);

        if (isFull()) {
            telemetry.addLine(">>> WARNING: INTAKE FULL (4/4) - HOARDING LIMIT <<<");
        }
    }

    public synchronized void addPowerTelemetry(Telemetry telemetry) {
        if (telemetry == null) return;

        telemetry.addLine("=== POWER / BATTERY DRAIN ===");
        telemetry.addData("Bus Voltage", String.format(Locale.US,
                "%.2f V (Min %.2f V | Drop %.2f V | %.2f V/min)",
                busVoltage, getMinVoltage(), getVoltageDrop(), getDrainRateVoltsPerMin()));
        telemetry.addData("Total Draw", String.format(Locale.US,
                "%.2f A | %.1f W | %.1f mAh", totalHubAmps, totalWatts, totalMah));

        ComponentStats topNow = getTopCurrentComponent();
        ComponentStats topTotal = getTopEnergyComponent();
        telemetry.addData("Top Drain", String.format(Locale.US,
                "Now: %s (%.2f A) | Total: %s (%.1f mAh)",
                topNow.name, topNow.currentAmps, topTotal.name, topTotal.cumulativeMah));

        for (HubReading hub : lastHubReadings) {
            telemetry.addData("Hub [" + hub.name + "]", String.format(Locale.US,
                    "%.2f V | 5V=%.2f V | Tot=%.2f A | I2C=%.2f A | GPIO=%.2f A | %.1f°C",
                    hub.busVoltage, hub.aux5vVoltage, hub.totalCurrentAmps,
                    hub.i2cCurrentAmps, hub.gpioCurrentAmps, hub.temperatureC));
        }

        for (ComponentStats stats : motorStats.values()) {
            String warn = stats.idleDrainFlag ? " [IDLE DRAIN!]" : "";
            telemetry.addData("  " + stats.name, String.format(Locale.US,
                    "%.2f A | %.1f W (%.0f%%) | pk %.1fA | %.1fmAh | pwr %.2f%s",
                    stats.currentAmps, stats.watts, stats.sharePercent,
                    stats.peakAmps, stats.cumulativeMah, stats.commandedPower, warn));
        }

        addNonMotorTelemetryLine(telemetry, i2cBusStats, " [HIGH I2C!]");
        addNonMotorTelemetryLine(telemetry, gpioBusStats, " [HIGH GPIO!]");
        addNonMotorTelemetryLine(telemetry, servoUsbStats, " [HIGH SERVO/USB!]");
    }

    private static void addNonMotorTelemetryLine(Telemetry telemetry, ComponentStats stats, String warnTag) {
        String warn = stats.idleDrainFlag ? warnTag : "";
        telemetry.addData("  " + stats.name, String.format(Locale.US,
                "%.2f A | %.1f W (%.0f%%) | pk %.1fA | %.1fmAh%s",
                stats.currentAmps, stats.watts, stats.sharePercent,
                stats.peakAmps, stats.cumulativeMah, warn));
    }
}
