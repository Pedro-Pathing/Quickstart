package org.firstinspires.ftc.teamcode;

import com.pedropathing.math.Pose;
import com.pedropathing.math.Velocity;

/** Field targets and shooting locations, in Pedro field inches. */
final class HiveFieldMap {
    private static final double FIELD_SIZE_IN = 144.0;
    private static final double TILE_SIZE_IN = 24.0;
    private static final double FENCE_DEPTH_TILES = 1.5;
    private static final double FENCE_DEPTH_IN = FENCE_DEPTH_TILES * TILE_SIZE_IN;

    // Each rectangle is {min X, min Y, max X, max Y}.
    private static final double[][] SHOOTING_ZONES = {
            {0, 0, FIELD_SIZE_IN, FENCE_DEPTH_IN},
            {0, FIELD_SIZE_IN - FENCE_DEPTH_IN, FIELD_SIZE_IN, FIELD_SIZE_IN}
    };
    private static final double ZONE_ENTRY_MARGIN_IN = 2.0;
    private static final double APPROACH_LOOKAHEAD_SEC = 0.4;

    enum Hive {
        // Goal coordinates from the Pinpoint field calibration.
        RED_LOW("Red Hive 1", Robot.PIPELINE_ID_RED,
                56.0, 54.0, 30, 37),
        RED_HIGH("Red Hive 2", Robot.PIPELINE_ID_RED_2,
                57.0, 92.0, 30, 37),
        BLUE_LOW("Blue Hive 1", Robot.PIPELINE_ID_BLUE,
                84.0, 51.0, 38, 45),
        BLUE_HIGH("Blue Hive 2", Robot.PIPELINE_ID_BLUE_2,
                85.0, 87.0, 38, 45);

        final String label;
        final int pipeline;
        final double x;
        final double y;
        // Each Limelight pipeline selects the CELL. These bounds reject other alliances' tags.
        final int firstTag;
        final int lastTag;

        Hive(String label, int pipeline, double x, double y, int firstTag, int lastTag) {
            this.label = label;
            this.pipeline = pipeline;
            this.x = x;
            this.y = y;
            this.firstTag = firstTag;
            this.lastTag = lastTag;
        }
    }

    /** Returns the alliance's HIVE closest to the given field position. */
    static Hive select(boolean blue, double robotX, double robotY) {
        Hive low = blue ? Hive.BLUE_LOW : Hive.RED_LOW;
        Hive high = blue ? Hive.BLUE_HIGH : Hive.RED_HIGH;
        return Math.hypot(low.x - robotX, low.y - robotY) <= Math.hypot(high.x - robotX, high.y - robotY)
                ? low : high;
    }

    static Hive forFieldHalf(boolean blue, boolean high) {
        if (high) {
            return blue ? Hive.BLUE_HIGH : Hive.RED_HIGH;
        }
        return blue ? Hive.BLUE_LOW : Hive.RED_LOW;
    }

    /** Returns the HIVE for a projected zone entry using Pinpoint's field-relative velocity. */
    static Hive approachedHive(Pose pose, Velocity velocity, boolean blue) {
        if (velocity == null || !Double.isFinite(velocity.vx) || !Double.isFinite(velocity.vy)) {
            return null;
        }
        Pose projected = new Pose(pose.x() + velocity.vx * APPROACH_LOOKAHEAD_SEC,
                pose.y() + velocity.vy * APPROACH_LOOKAHEAD_SEC, pose.heading());
        return inShootingZone(projected, false) ? select(blue, projected.x(), projected.y()) : null;
    }

    static boolean inShootingZone(Pose pose, boolean wasInZone) {
        double margin = wasInZone ? 0.0 : ZONE_ENTRY_MARGIN_IN;
        for (double[] zone : SHOOTING_ZONES) {
            if (pose.x() >= zone[0] + margin && pose.x() <= zone[2] - margin
                    && pose.y() >= zone[1] + margin && pose.y() <= zone[3] - margin) {
                return true;
            }
        }
        return false;
    }
}
