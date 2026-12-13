package org.firstinspires.ftc.teamcode;

/**
 * Hardware-decoupled helper that determines whether the hive just shot at is still
 * {@link HiveStatus#UP} or has tipped ({@link HiveStatus#DOWN}) based on Limelight
 * AprilTag visibility over a short observation window.
 *
 * <p>Requires {@code minDetectedFrames} valid detections to confirm {@code UP} (rejecting
 * single-frame false positives) and declares {@code DOWN} once {@code observationWindowMs}
 * elapses without reaching that threshold.</p>
 */
public class HiveStatusChecker {

    public enum HiveStatus {
        CHECKING,
        UP,
        DOWN
    }

    public static final double DEFAULT_OBSERVATION_MS = 700.0;
    public static final int DEFAULT_MIN_DETECTED_FRAMES = 3;

    private final double observationWindowMs;
    private final int minDetectedFrames;

    private int detectedFrames = 0;
    private int sampleCount = 0;
    private HiveStatus lastStatus = HiveStatus.CHECKING;

    public HiveStatusChecker() {
        this(DEFAULT_OBSERVATION_MS, DEFAULT_MIN_DETECTED_FRAMES);
    }

    public HiveStatusChecker(double observationWindowMs, int minDetectedFrames) {
        this.observationWindowMs = Math.max(50.0, observationWindowMs);
        this.minDetectedFrames = Math.max(1, minDetectedFrames);
    }

    /**
     * Resets frame counters before starting a new hive check observation window.
     */
    public void reset() {
        detectedFrames = 0;
        sampleCount = 0;
        lastStatus = HiveStatus.CHECKING;
    }


    /**
     * Feeds one Limelight observation sample and returns the resulting hive status.
     *
     * @param tagVisible Whether the active side's hive AprilTag is currently visible.
     * @param elapsedMs  Milliseconds elapsed since {@link #reset()} was called.
     * @return {@link HiveStatus#UP} once enough detections confirm the hive is still up,
     *         {@link HiveStatus#DOWN} once the window expires without enough detections,
     *         or {@link HiveStatus#CHECKING} while still observing.
     */
    public HiveStatus update(boolean tagVisible, double elapsedMs) {
        if (lastStatus != HiveStatus.CHECKING) {
            return lastStatus;
        }

        sampleCount++;
        if (tagVisible) {
            detectedFrames++;
            if (detectedFrames >= minDetectedFrames) {
                lastStatus = HiveStatus.UP;
                return lastStatus;
            }
        }

        if (elapsedMs >= observationWindowMs) {
            lastStatus = HiveStatus.DOWN;
            return lastStatus;
        }

        return HiveStatus.CHECKING;
    }

    public HiveStatus getLastStatus() {
        return lastStatus;
    }

    public int getDetectedFrames() {
        return detectedFrames;
    }

    public int getSampleCount() {
        return sampleCount;
    }

    public double getObservationWindowMs() {
        return observationWindowMs;
    }

    public int getMinDetectedFrames() {
        return minDetectedFrames;
    }
}
