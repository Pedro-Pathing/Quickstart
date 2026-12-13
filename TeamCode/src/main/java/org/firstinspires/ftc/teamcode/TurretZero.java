package org.firstinspires.ftc.teamcode;

import com.qualcomm.robotcore.util.ReadWriteFile;

import org.firstinspires.ftc.robotcore.internal.system.AppUtil;

import java.io.File;

/**
 * The turret's saved 0° (straight ahead), shared by every OpMode.
 *
 * Stored on the Robot Controller as {@code turretZero.txt} = "zeroEncoderDeg,direction", where
 * {@code zeroEncoderDeg} is the absolute encoder angle (0-360) at which the turret points straight
 * ahead and {@code direction} is the encoder sign chosen with Y in the Turret Encoder Test.
 * Set it with X in the Turret Encoder Test (or Back in the TurretTracker OpModes).
 */
public final class TurretZero {

    public static final String FILE_NAME = "turretZero.txt";
    public static final double DEFAULT_DIRECTION = 1.0;

    public final double zeroEncoderDeg;
    public final double direction;

    private TurretZero(double zeroEncoderDeg, double direction) {
        this.zeroEncoderDeg = zeroEncoderDeg;
        this.direction = direction < 0 ? -1.0 : 1.0;
    }

    /** Returns the saved zero, or null if none has been saved (or it can't be read). */
    public static TurretZero load() {
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            if (!file.exists()) return null;
            String[] parts = ReadWriteFile.readFile(file).trim().split(",");
            double direction = parts.length > 1 ? Double.parseDouble(parts[1]) : DEFAULT_DIRECTION;
            return new TurretZero(Double.parseDouble(parts[0]), direction);
        } catch (Exception e) {
            return null;
        }
    }

    public static void save(double zeroEncoderDeg, double direction) {
        try {
            File file = AppUtil.getInstance().getSettingsFile(FILE_NAME);
            ReadWriteFile.writeFile(file, zeroEncoderDeg + "," + (direction < 0 ? -1.0 : 1.0));
        } catch (Exception ignored) {
        }
    }

    /** Saves a new zero, keeping the previously saved direction. */
    public static void saveZero(double zeroEncoderDeg) {
        TurretZero existing = load();
        save(zeroEncoderDeg, existing != null ? existing.direction : DEFAULT_DIRECTION);
    }
}
