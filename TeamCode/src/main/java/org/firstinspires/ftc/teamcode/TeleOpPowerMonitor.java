package org.firstinspires.ftc.teamcode;

import com.qualcomm.hardware.lynx.LynxModule;
import com.qualcomm.hardware.lynx.LynxNackException;
import com.qualcomm.hardware.lynx.commands.core.LynxGetADCCommand;
import com.qualcomm.robotcore.hardware.DcMotorEx;
import com.qualcomm.robotcore.hardware.HardwareMap;
import com.qualcomm.robotcore.hardware.Servo;
import com.qualcomm.robotcore.util.RobotLog;
import org.firstinspires.ftc.robotcore.external.navigation.CurrentUnit;
import org.firstinspires.ftc.robotcore.external.navigation.VoltageUnit;
import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.BufferedWriter;
import java.io.File;
import java.io.FileOutputStream;
import java.io.IOException;
import java.io.OutputStreamWriter;
import java.nio.charset.StandardCharsets;
import java.text.SimpleDateFormat;
import java.util.Date;
import java.util.Locale;
import java.util.function.DoubleSupplier;

/** Records a session using the hub and device assignments in SciRavens.xml. */
final class TeleOpPowerMonitor {
    private static final String TAG = "TeleOpPowerMonitor";
    private static final long SAMPLE_INTERVAL_NS = 200_000_000L;
    private static final int ROWS_PER_FLUSH = 5;

    private final Hub control;
    private final Hub expansion;
    private BufferedWriter writer;
    private String status;
    private String fileName;
    private long startNs;
    private long nextSampleNs;
    private int rowsSinceFlush;

    TeleOpPowerMonitor(HardwareMap hardwareMap, FlowerArm flowerArm) {
        Servo gateServo = hardwareMap.tryGet(Servo.class, "gateServo");
        control = new Hub(hardwareMap, "control", 173, "gateServo_position",
                gateServo == null ? null : gateServo::getPosition,
                "leftFront", "rightFront", "leftRear", "rightRear");
        expansion = new Hub(hardwareMap, "expansion", 5, "flowerLimit_pressed",
                () -> flowerArm.isHomeSwitchPressed() ? 1.0 : 0.0,
                "intakeMotor", "turretMotor", "shooterMotor");
    }

    void start() {
        File directory = new File(AppUtil.ROBOT_DATA_DIR, "power-logs");
        try {
            if (!directory.isDirectory() && !directory.mkdirs()) {
                throw new IOException("Could not create " + directory);
            }
            String timestamp = new SimpleDateFormat("yyyyMMdd-HHmmss", Locale.US).format(new Date());
            File file = File.createTempFile("teleop-" + timestamp + "-", ".csv", directory);
            fileName = file.getName();
            writer = new BufferedWriter(new OutputStreamWriter(
                    new FileOutputStream(file), StandardCharsets.UTF_8));
            StringBuilder header = new StringBuilder("time_s,shooter_target_ticks_s,shooter_actual_ticks_s");
            control.appendHeader(header);
            expansion.appendHeader(header);
            writer.write(header.append(",total_input_w,sample_ms").toString());
            writer.newLine();
            writer.flush();
            startNs = System.nanoTime();
            nextSampleNs = startNs;
            status = "Recording " + fileName;
            RobotLog.ii(TAG, "Recording %s", file.getAbsolutePath());
        } catch (IOException | RuntimeException error) {
            fail(error);
        }
    }

    void sample(double shooterTarget, double shooterVelocity) {
        if (writer == null) return;
        long now = System.nanoTime();
        if (now - nextSampleNs < 0) return;

        StringBuilder row = new StringBuilder(384);
        row.append((now - startNs) / 1e9);
        append(row, shooterTarget);
        append(row, shooterVelocity);
        double controlWatts = control.appendSample(row);
        double expansionWatts = expansion.appendSample(row);
        append(row, controlWatts + expansionWatts);
        long finished = System.nanoTime();
        append(row, (finished - now) / 1e6);
        nextSampleNs = Math.max(now + SAMPLE_INTERVAL_NS, finished + SAMPLE_INTERVAL_NS / 2);

        try {
            writer.write(row.toString());
            writer.newLine();
            if (++rowsSinceFlush >= ROWS_PER_FLUSH) {
                writer.flush();
                rowsSinceFlush = 0;
            }
        } catch (IOException error) {
            fail(error);
        }
    }

    String status() {
        return status;
    }

    void stop() {
        if (writer == null) return;
        try {
            writer.close();
            status = "Saved " + fileName;
            RobotLog.ii(TAG, "%s", status);
        } catch (IOException error) {
            status = "Could not finish " + fileName;
            RobotLog.ee(TAG, error, "%s", status);
        } finally {
            writer = null;
        }
    }

    private void fail(Exception error) {
        stop();
        status = "Logging stopped: " + error.getMessage();
        RobotLog.ee(TAG, error, "%s", status);
    }

    private static void append(StringBuilder row, double value) {
        row.append(',');
        if (Double.isFinite(value)) row.append(value);
    }

    private static double read(DoubleSupplier sensor) {
        try {
            return sensor.getAsDouble();
        } catch (RuntimeException error) {
            return Double.NaN;
        }
    }

    private static final class Hub {
        private final String prefix;
        private final LynxModule module;
        private final String mechanismColumn;
        private final DoubleSupplier mechanismReading;
        private final String[] motorNames;
        private final DcMotorEx[] motors;

        Hub(HardwareMap map, String prefix, int address, String mechanismColumn,
            DoubleSupplier mechanismReading, String... motorNames) {
            this.prefix = prefix;
            LynxModule found = null;
            for (LynxModule candidate : map.getAll(LynxModule.class)) {
                if (candidate.getModuleAddress() == address) {
                    found = candidate;
                    break;
                }
            }
            module = found;
            if (module == null) RobotLog.ww(TAG, "Hub %s (address %d) unavailable", prefix, address);
            this.mechanismColumn = mechanismColumn;
            this.mechanismReading = mechanismReading;
            this.motorNames = motorNames;
            motors = new DcMotorEx[motorNames.length];
            for (int i = 0; i < motorNames.length; i++) {
                motors[i] = map.tryGet(DcMotorEx.class, motorNames[i]);
            }
        }

        void appendHeader(StringBuilder header) {
            header.append(',').append(prefix).append("_input_v")
                    .append(',').append(prefix).append("_input_a")
                    .append(',').append(prefix).append("_input_w")
                    .append(',').append(prefix).append("_servo_rail_a")
                    .append(',').append(mechanismColumn);
            for (String name : motorNames) {
                header.append(',').append(name).append("_a")
                        .append(',').append(name).append("_command");
            }
        }

        double appendSample(StringBuilder row) {
            double volts = module == null ? Double.NaN : read(() -> module.getInputVoltage(VoltageUnit.VOLTS));
            double amps = module == null ? Double.NaN : read(() -> module.getCurrent(CurrentUnit.AMPS));
            // The SDK can return 0 V when a hub read fails.
            if (volts <= 0) volts = Double.NaN;
            double watts = volts * amps;
            append(row, volts);
            append(row, amps);
            append(row, watts);
            append(row, readServoRailAmps());
            append(row, mechanismReading == null ? Double.NaN : read(mechanismReading));
            for (DcMotorEx motor : motors) {
                append(row, motor == null ? Double.NaN : read(() -> motor.getCurrent(CurrentUnit.AMPS)));
                append(row, motor == null ? Double.NaN : read(motor::getPower));
            }
            return watts;
        }

        private double readServoRailAmps() {
            if (module == null) return Double.NaN;
            // The Lynx ADC exposes one shared current channel for all six servo ports.
            try {
                LynxGetADCCommand command = new LynxGetADCCommand(module,
                        LynxGetADCCommand.Channel.SERVO_CURRENT, LynxGetADCCommand.Mode.ENGINEERING);
                return command.sendReceive().getValue() / 1000.0;
            } catch (InterruptedException error) {
                Thread.currentThread().interrupt();
                return Double.NaN;
            } catch (LynxNackException | RuntimeException error) {
                return Double.NaN;
            }
        }
    }
}
